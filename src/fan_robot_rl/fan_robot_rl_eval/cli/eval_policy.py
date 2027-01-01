#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import jax
import jax.numpy as jnp
import numpy as np

from fan_robot_rl_train.aero.model import fan_dynamic_directions
from fan_robot_rl_train.cli.common import env_params_from_config
from fan_robot_rl_train.config import load_config
from fan_robot_rl_train.envs.jax_env import reset_env, step_env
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
    parser.add_argument("--episodes", type=int, default=4)
    parser.add_argument("--seed", type=int, default=123)
    parser.add_argument("--rollout", default=None)
    parser.add_argument(
        "--no-zenoh",
        action="store_true",
        help="disable publishing actuator commands over Zenoh",
    )
    parser.add_argument("--zenoh-key", default=DEFAULT_FAN_COMMAND_KEY)
    parser.add_argument("--zenoh-config", default=None, help="optional Zenoh JSON5 config file")
    parser.add_argument(
        "--no-ball-position-sub",
        action="store_true",
        help="disable subscribing to ball positions over Zenoh",
    )
    parser.add_argument("--ball-position-key", default=DEFAULT_BALL_POSITION_KEY)
    parser.add_argument("--app-state-key", default=DEFAULT_ROBOT_STATE_KEY)
    parser.add_argument("--no-app-state-sub", action="store_true")
    parser.add_argument(
        "--realtime",
        action="store_true",
        help="pace policy steps using the configured environment dt",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = load_config(args.config)
    env_params = env_params_from_config(config)
    params = load_policy(args.checkpoint)

    total_returns = []
    records: dict[str, list[np.ndarray | float | int]] = {field: [] for field in ROLLOUT_FIELDS}
    episode_lengths: list[int] = []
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
        for episode in range(args.episodes):
            key = jax.random.PRNGKey(args.seed + episode)
            state, obs = reset_env(key, env_params)
            episode_return = 0.0
            episode_steps = 0
            last_wallclock = time.monotonic()
            for step in range(env_params.env.episode_length):
                state, obs = inject_latest_ball_position(state, obs, position_subscriber)
                mean, _, _ = apply_actor_critic(params, obs[None, :])
                action = jnp.squeeze(mean, axis=0)
                out = step_env(state, action, env_params)
                episode_return += float(out.reward)
                records["t"].append(step * env_params.env.dt)
                records["p"].append(np.asarray(out.state.position))
                records["v"].append(np.asarray(out.state.velocity))
                records["p_target"].append(np.asarray(out.state.target))
                records["action_raw"].append(np.asarray(action))
                records["action_filtered"].append(np.asarray(out.info["action_filtered"]))
                records["fan_throttle"].append(np.asarray(out.info["throttle"]))
                records["ball_air_speed_mps"].append(np.asarray(out.info["ball_air_speed_mps"]))
                records["fan_force"].append(np.asarray(out.info["fan_forces"]))
                records["F_aero_total"].append(np.asarray(out.info["aero_force"]))
                records["reward"].append(float(out.reward))
                records["done"].append(bool(out.done))
                records["done_reason"].append(int(out.info["done_reason"]))
                records["estimator_valid"].append(float(out.info["estimator_valid"]))
                records["safety_state"].append(np.asarray(out.info["safety_state"]))
                if command_publisher is not None:
                    app_state = app_state_subscriber.latest_state() if app_state_subscriber else None
                    output_allowed = app_state_subscriber is None or (
                        app_state is not None and
                        app_state["state"] == "active"
                        and app_state["phase"] in {"ready", "tracking"}
                    )
                    command_publisher.publish(
                        out.info["throttle"],
                        fan_dynamic_directions(out.info["gimbal_angles"], env_params.aero),
                        enabled=not bool(out.done) and output_allowed,
                    )
                if args.realtime:
                    target = last_wallclock + float(env_params.env.dt)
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
    finally:
        if command_publisher is not None:
            command_publisher.close()
        if position_subscriber is not None:
            position_subscriber.close()
        if app_state_subscriber is not None:
            app_state_subscriber.close()

    summary = {
        "episodes": args.episodes,
        "mean_return": float(np.mean(total_returns)),
        "min_return": float(np.min(total_returns)),
        "max_return": float(np.max(total_returns)),
    }
    print(json.dumps(summary, sort_keys=True))
    if args.rollout:
        records["episode_lengths"] = episode_lengths
        save_rollout_npz(Path(args.rollout), records)


if __name__ == "__main__":
    main()
