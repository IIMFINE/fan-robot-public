#!/usr/bin/env python3
"""带 Web 实时可视化的 eval CLI。

行为接近 ``fan-robot-eval``：加载 checkpoint，逐帧仿真，可选保存 rollout npz。
区别在于：
- 启动时会拉起一个轻量 Web 服务（默认 ``0.0.0.0:8989``），浏览器访问即可看到三视图。
- 每仿真一帧就推送给浏览器，因此整个 episode 的运动轨迹是"边跑边出现"的。
- 默认 ``--throttle-fps`` 把推送速率限制在 30 fps，避免 JAX 跑得太快导致前端被淹没。
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Iterator

import jax
import jax.numpy as jnp
import numpy as np

from fan_robot_rl_train.aero.model import (
    fan_dynamic_directions,
    fan_positions_from_inradius,
    fan_vectors,
)
from fan_robot_rl_train.cli.common import env_params_from_config
from fan_robot_rl_train.config import load_config
from fan_robot_rl_train.envs.jax_env import observation_from_state, reset_env, step_env
from fan_robot_rl_train.policies.networks import apply_actor_critic
from fan_robot_rl_train.policies.ppo import load_policy
from fan_robot_rl_eval.communication import (
    DEFAULT_BALL_POSITION_KEY,
    DEFAULT_FAN_COMMAND_KEY,
    DEFAULT_ROBOT_STATE_KEY,
    ZenohBallPositionSubscriber,
    ZenohFanCommandPublisher,
    ZenohRobotStateSubscriber,
)
from fan_robot_rl_eval.logging.rollout import save_rollout_npz
from fan_robot_rl_eval.runtime import inject_latest_ball_position
from fan_robot_rl_eval.visualization.live_eval import LiveEvalServer

ROLLOUT_FIELDS = (
    "t",
    "p",
    "v",
    "p_target",
    "action_raw",
    "action_filtered",
    "fan_throttle",
    "ball_air_speed_mps",
    "fan_force",
    "F_aero_total",
    "reward",
    "done",
    "done_reason",
    "estimator_valid",
    "safety_state",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--config", default="src/fan_robot_rl/configs/train/ppo.toml")
    parser.add_argument(
        "--episodes",
        type=int,
        default=4,
        help="跑多少个 episode；传 0 或负数表示无限运行直到容器被停止",
    )
    parser.add_argument("--seed", type=int, default=123)
    parser.add_argument("--rollout", default=None, help="可选：保存 rollout 到 npz")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8989)
    parser.add_argument(
        "--throttle-fps",
        type=float,
        default=30.0,
        help="推送给浏览器的最大帧率，<=0 表示不限速",
    )
    parser.add_argument(
        "--realtime",
        action="store_true",
        help="按照仿真 dt 等比放慢，让浏览器看到的运动是真实时间速度",
    )
    parser.add_argument(
        "--wait-for-client",
        action="store_true",
        help="启动后阻塞，直到至少一个浏览器接入再开始仿真",
    )
    parser.add_argument(
        "--loop",
        action="store_true",
        help="跑完所有 episode 后从头再来，便于长时间观察",
    )
    parser.add_argument(
        "--no-zenoh",
        action="store_true",
        help="关闭通过 Zenoh 发布执行器命令",
    )
    parser.add_argument("--zenoh-key", default=DEFAULT_FAN_COMMAND_KEY)
    parser.add_argument("--zenoh-config", default=None, help="可选的 Zenoh JSON5 配置文件")
    parser.add_argument(
        "--no-ball-position-sub",
        action="store_true",
        help="关闭通过 Zenoh 订阅小球位置",
    )
    parser.add_argument("--ball-position-key", default=DEFAULT_BALL_POSITION_KEY)
    parser.add_argument("--app-state-key", default=DEFAULT_ROBOT_STATE_KEY)
    parser.add_argument("--no-app-state-sub", action="store_true")
    return parser.parse_args()


def _scene_payload(env_params, aero_cfg) -> dict:
    fan_pos = np.asarray(fan_positions_from_inradius(aero_cfg.fan_triangle_inradius_m))
    fan_dir = np.asarray(fan_vectors(aero_cfg))
    return {
        "workspace": {
            "xy_limit_m": float(env_params.env.workspace_xy_limit_m),
            "z_min_m": float(env_params.env.workspace_z_min_m),
            "z_max_m": float(env_params.env.workspace_z_max_m),
            "target_default": list(map(float, env_params.env.target_position)),
        },
        "fans": [
            {
                "position": [float(v) for v in fan_pos[i]],
                "direction": [float(v) for v in fan_dir[i]],
            }
            for i in range(fan_pos.shape[0])
        ],
        "dt": float(env_params.env.dt),
        "episode_length": int(env_params.env.episode_length),
    }


def _frame_payload(
    *,
    episode: int,
    total_episodes: int | None,
    step: int,
    t: float,
    out,
    action,
    reward: float,
    fan_directions: np.ndarray,
) -> dict:
    aero_force = np.asarray(out.info["aero_force"])
    gimbal = np.asarray(out.info["gimbal_angles"])  # (3, 2) 弧度
    return {
        "type": "frame",
        "episode": episode,
        "total_episodes": total_episodes,
        "step": step,
        "t": float(t),
        "position": [float(v) for v in np.asarray(out.state.position)],
        "velocity": [float(v) for v in np.asarray(out.state.velocity)],
        "target": [float(v) for v in np.asarray(out.state.target)],
        "action": [float(v) for v in np.asarray(action)],
        "throttle": [float(v) for v in np.asarray(out.info["throttle"])],
        "gimbal_angles": [[float(g) for g in row] for row in gimbal],
        "fan_directions": [[float(v) for v in row] for row in fan_directions],
        "aero_force": [float(v) for v in aero_force],
        "aero_force_norm": float(np.linalg.norm(aero_force)),
        "reward": float(reward),
        "done": bool(out.done),
        "done_reason": int(out.info["done_reason"]),
    }


def _run_once(
    *,
    args: argparse.Namespace,
    env_params,
    params,
    server: LiveEvalServer,
    command_publisher: ZenohFanCommandPublisher | None,
    position_subscriber: ZenohBallPositionSubscriber | None,
    app_state_subscriber: ZenohRobotStateSubscriber | None,
    record: bool,
) -> tuple[list[float], list[int], dict[str, list]]:
    records: dict[str, list] = {field: [] for field in ROLLOUT_FIELDS} if record else {}
    total_returns: list[float] = []
    episode_lengths: list[int] = []

    min_interval = 0.0 if args.throttle_fps <= 0 else 1.0 / args.throttle_fps
    sim_dt = float(env_params.env.dt)
    infinite = args.episodes <= 0
    total_episodes_for_payload: int | None = None if infinite else args.episodes
    # 无限模式下用 itertools.count，不预先分配也不会回绕
    if infinite:
        from itertools import count

        episode_iter: Iterator[int] = count()
    else:
        episode_iter = iter(range(args.episodes))

    # 跨 episode 累计的"墙钟时间"：t 不在 episode 边界清零，便于前端绘制连续轨迹
    t_offset = 0.0
    # 上一 episode 结束时的 (position, velocity)；非 None 时，新 episode 不再随机化初值
    carry_position: jax.Array | None = None
    carry_velocity: jax.Array | None = None

    for episode in episode_iter:
        key = jax.random.PRNGKey(args.seed + episode)
        state, obs = reset_env(key, env_params)
        if carry_position is not None:
            # 沿用上一 episode 末态的位置 / 速度，target 仍由 reset_env 抽取
            state = state._replace(position=carry_position, velocity=carry_velocity)
            obs = observation_from_state(state)
        # 如果前端已经设了 user target，episode 一开始就接管，避免被 reset_env 的随机 target 覆盖
        user_target = server.get_user_target()
        if user_target is not None:
            state = state._replace(target=jnp.asarray(user_target, dtype=jnp.float32))
            obs = observation_from_state(state)
        episode_return = 0.0
        episode_steps = 0
        last_emit = 0.0
        last_wallclock = time.monotonic()
        for step in range(env_params.env.episode_length):
            # 每帧读取一次前端目标；用户改 target 时立刻反映到下一步动作
            user_target = server.get_user_target()
            if user_target is not None:
                new_target = jnp.asarray(user_target, dtype=jnp.float32)
                if not bool(jnp.allclose(state.target, new_target)):
                    state = state._replace(target=new_target)
                    obs = observation_from_state(state)
            state, obs = inject_latest_ball_position(state, obs, position_subscriber)
            mean, _, _ = apply_actor_critic(params, obs[None, :])
            action = jnp.squeeze(mean, axis=0)
            out = step_env(state, action, env_params)
            reward_value = float(out.reward)
            episode_return += reward_value
            fan_directions = None

            if command_publisher is not None:
                fan_directions = np.asarray(
                    fan_dynamic_directions(out.info["gimbal_angles"], env_params.aero)
                )
                app_output_allowed = True
                if app_state_subscriber is not None:
                    app_state = app_state_subscriber.latest_state()
                    app_output_allowed = app_state is not None and (
                        app_state["state"] == "active"
                        and app_state["phase"] in {"ready", "tracking"}
                    )
                command_publisher.publish(
                    out.info["throttle"],
                    fan_directions,
                    enabled=not bool(out.done) and app_output_allowed,
                )

            if record:
                records["t"].append(step * sim_dt)
                records["p"].append(np.asarray(out.state.position))
                records["v"].append(np.asarray(out.state.velocity))
                records["p_target"].append(np.asarray(out.state.target))
                records["action_raw"].append(np.asarray(action))
                records["action_filtered"].append(np.asarray(out.info["action_filtered"]))
                records["fan_throttle"].append(np.asarray(out.info["throttle"]))
                records["ball_air_speed_mps"].append(np.asarray(out.info["ball_air_speed_mps"]))
                records["fan_force"].append(np.asarray(out.info["fan_forces"]))
                records["F_aero_total"].append(np.asarray(out.info["aero_force"]))
                records["reward"].append(reward_value)
                records["done"].append(bool(out.done))
                records["done_reason"].append(int(out.info["done_reason"]))
                records["estimator_valid"].append(float(out.info["estimator_valid"]))
                records["safety_state"].append(np.asarray(out.info["safety_state"]))

            now = time.monotonic()
            if min_interval == 0.0 or (now - last_emit) >= min_interval or bool(out.done):
                if fan_directions is None:
                    fan_directions = np.asarray(
                        fan_dynamic_directions(out.info["gimbal_angles"], env_params.aero)
                    )
                server.publish(
                    _frame_payload(
                        episode=episode,
                        total_episodes=total_episodes_for_payload,
                        step=step,
                        t=t_offset + step * sim_dt,
                        out=out,
                        action=action,
                        reward=reward_value,
                        fan_directions=fan_directions,
                    )
                )
                last_emit = now

            if args.realtime:
                target = last_wallclock + sim_dt
                sleep_for = target - time.monotonic()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                last_wallclock = time.monotonic()

            episode_steps += 1
            state, obs = out.state, out.observation
            if bool(out.done):
                break

        episode_lengths.append(episode_steps)
        total_returns.append(episode_return)

        # episode 结束，计算统计并发送
        final_dist = float(jnp.linalg.norm(state.position - state.target))
        server.publish(
            {
                "type": "episode_end",
                "episode": episode,
                "total_episodes": total_episodes_for_payload,
                "steps": episode_steps,
                "return": episode_return,
                "duration_s": float(episode_steps * sim_dt),
                "final_distance_m": final_dist,
                "done": bool(out.done),
                "done_reason": int(out.info["done_reason"]),
            }
        )

        # 无限模式 + 真正失败（越界 / 太快 / NaN / estimator）才暂停等 reset；
        # timeout (reason=5) 视为正常长跑完成，自动续下一轮。
        done_reason_value = int(out.info["done_reason"])
        is_failure = bool(out.done) and done_reason_value not in (0, 5)
        if infinite and is_failure:
            server.publish({"type": "paused", "reason": "episode_failed"})
            reset_event = server.wait_for_reset()
            if not reset_event:  # 用户关闭浏览器 / 容器被停止
                break

        # 让下一个 episode 从当前末态继续：保留位置 / 速度，并把 t 累加，使前端时间轴连续。
        # 但若上一 episode 是因为越界 / 失稳 / NaN 终止，把末态搬过去会让新 episode 立即又 done，
        # 这种情况下放弃 carry，回退到 reset_env 随机起点。
        if is_failure:
            carry_position = None
            carry_velocity = None
        else:
            carry_position = state.position
            carry_velocity = state.velocity
        t_offset += episode_steps * sim_dt

    return total_returns, episode_lengths, records


def _serve(
    *,
    args: argparse.Namespace,
    env_params,
    params,
    server: LiveEvalServer,
    command_publisher: ZenohFanCommandPublisher | None,
    position_subscriber: ZenohBallPositionSubscriber | None,
    app_state_subscriber: ZenohRobotStateSubscriber | None,
) -> None:
    print(
        json.dumps(
            {
                "status": "live",
                "url": f"http://{args.host}:{args.port}/",
                "episodes": args.episodes if args.episodes > 0 else "infinite",
                "tip": "在浏览器打开上面的 URL 即可实时观察小球轨迹",
            }
        ),
        flush=True,
    )
    server.publish(
        {
            "type": "meta",
            "episodes": args.episodes if args.episodes > 0 else None,
            "dt": float(env_params.env.dt),
        }
    )

    if args.wait_for_client:
        print("[eval-sim] waiting for at least one browser client …", flush=True)
        server.wait_for_clients()

    infinite_mode = args.episodes <= 0
    # 无限模式下保存 rollout 没有意义（数组会无限增长且永远不结束），强制关闭
    record = bool(args.rollout) and not infinite_mode
    if args.rollout and infinite_mode:
        print("[eval-sim] infinite mode: --rollout is ignored", flush=True)

    first_pass = True
    while True:
        total_returns, episode_lengths, records = _run_once(
            args=args,
            env_params=env_params,
            params=params,
            server=server,
            command_publisher=command_publisher,
            position_subscriber=position_subscriber,
            app_state_subscriber=app_state_subscriber,
            record=record and first_pass,
        )
        summary = {
            "episodes": len(total_returns),
            "mean_return": float(np.mean(total_returns)) if total_returns else 0.0,
            "min_return": float(np.min(total_returns)) if total_returns else 0.0,
            "max_return": float(np.max(total_returns)) if total_returns else 0.0,
        }
        print(json.dumps(summary, sort_keys=True), flush=True)

        if record and first_pass and args.rollout:
            records["episode_lengths"] = episode_lengths
            save_rollout_npz(Path(args.rollout), records)
            print(json.dumps({"rollout": args.rollout}), flush=True)
        first_pass = False
        # 无限模式下 _run_once 自身就不会返回，外层循环不需要再走；
        # 有限模式下根据 --loop 决定是否再来一遍
        if infinite_mode or not args.loop:
            break


def main() -> None:
    args = parse_args()
    config = load_config(args.config)
    env_params = env_params_from_config(config)
    params = load_policy(args.checkpoint)

    scene = _scene_payload(env_params, env_params.aero)
    scene["episodes"] = args.episodes if args.episodes > 0 else None
    server = LiveEvalServer(host=args.host, port=args.port, scene=scene)
    command_publisher = None
    position_subscriber = None
    app_state_subscriber = None

    try:
        if not args.no_zenoh:
            command_publisher = ZenohFanCommandPublisher(
                key_expr=args.zenoh_key,
                config_path=args.zenoh_config,
            )
        if not args.no_ball_position_sub:
            position_subscriber = ZenohBallPositionSubscriber(
                key_expr=args.ball_position_key,
                config_path=args.zenoh_config,
            )
        if not args.no_zenoh and not args.no_app_state_sub:
            app_state_subscriber = ZenohRobotStateSubscriber(
                key_expr=args.app_state_key,
                config_path=args.zenoh_config,
            )
        server.start()
        _serve(
            args=args,
            env_params=env_params,
            params=params,
            server=server,
            command_publisher=command_publisher,
            position_subscriber=position_subscriber,
            app_state_subscriber=app_state_subscriber,
        )
    finally:
        server.stop()
        if command_publisher is not None:
            command_publisher.close()
        if position_subscriber is not None:
            position_subscriber.close()
        if app_state_subscriber is not None:
            app_state_subscriber.close()


if __name__ == "__main__":
    main()
