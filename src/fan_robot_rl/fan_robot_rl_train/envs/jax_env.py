from __future__ import annotations

from dataclasses import dataclass
from typing import NamedTuple

import jax
import jax.numpy as jnp

from fan_robot_rl_train.aero.model import AeroConfig, compute_aero_force
from fan_robot_rl_train.safety.action import (
    ACTION_DIM_TOTAL,
    ActionLimits,
    SafetyConfig,
    apply_action_safety,
)

# 3 风扇油门 + 3×2 万向节角度 = 9 维 action
ACTION_DIM = ACTION_DIM_TOTAL


class EnvState(NamedTuple):
    position: jax.Array
    velocity: jax.Array
    target: jax.Array
    previous_action: jax.Array
    step_count: jax.Array
    invalid_count: jax.Array
    done: jax.Array
    key: jax.Array


class StepOutput(NamedTuple):
    state: EnvState
    observation: jax.Array
    reward: jax.Array
    done: jax.Array
    info: dict[str, jax.Array]


@dataclass(frozen=True)
class RewardConfig:
    w_p: float = 180.0
    w_v: float = 8.0
    w_u: float = 0.015
    w_delta_u: float = 0.08
    alive_bonus: float = 0.05
    terminal_penalty: float = 5.0


@dataclass(frozen=True)
class EnvConfig:
    dt: float = 0.02
    episode_length: int = 500
    workspace_xy_limit_m: float = 0.22
    workspace_z_min_m: float = 0.04
    workspace_z_max_m: float = 0.36
    max_speed_mps: float = 3.5
    max_invalid_frames: int = 6
    init_position_noise_m: float = 0.025
    init_velocity_noise_mps: float = 0.03
    target_position: tuple[float, float, float] = (0.0, 0.0, 0.18)
    target_noise_m: float = 0.0
    # 为 True 时：每个 episode 在整个工作空间内独立均匀采样 target 与初始位置，
    # 用于训练"飞到任意 target"的策略；为 False 时走原"target 附近悬停"逻辑。
    target_random: bool = False
    # target_random=True 时，与工作空间六个面之间留出的安全边距（米），
    # 避免起点 / 目标紧贴边界，一开局就触发 out_of_bounds。
    target_random_margin_m: float = 0.04
    observation_noise_position_m: float = 0.001
    observation_noise_velocity_mps: float = 0.004
    dropout_probability: float = 0.0
    reward: RewardConfig = RewardConfig()


@dataclass(frozen=True)
class EnvParams:
    env: EnvConfig = EnvConfig()
    aero: AeroConfig = AeroConfig()
    limits: ActionLimits = ActionLimits()
    safety: SafetyConfig = SafetyConfig()


def observation_from_state(
    state: EnvState,
    estimator_valid: jax.Array = jnp.array(1.0, dtype=jnp.float32),
) -> jax.Array:
    covariance_summary = jnp.array([1.0 - estimator_valid], dtype=jnp.float32)
    return jnp.concatenate(
        [
            state.position - state.target,
            state.velocity,
            state.previous_action,
            state.target,
            covariance_summary,
        ]
    ).astype(jnp.float32)


def reset_env(key: jax.Array, params: EnvParams) -> tuple[EnvState, jax.Array]:
    key, p_key, v_key, target_key = jax.random.split(key, 4)
    base_target = jnp.array(params.env.target_position, dtype=jnp.float32)

    if params.env.target_random:
        # 在整个工作空间内独立均匀采样 target 与初始位置，让策略看到完整的"飞行"任务。
        margin = params.env.target_random_margin_m
        xy_lim = params.env.workspace_xy_limit_m - margin
        z_min = params.env.workspace_z_min_m + margin
        z_max = params.env.workspace_z_max_m - margin
        low = jnp.array([-xy_lim, -xy_lim, z_min], dtype=jnp.float32)
        high = jnp.array([xy_lim, xy_lim, z_max], dtype=jnp.float32)
        target = jax.random.uniform(target_key, (3,), minval=low, maxval=high)
        position = jax.random.uniform(p_key, (3,), minval=low, maxval=high)
    else:
        target_noise = jax.random.uniform(target_key, (3,), minval=-1.0, maxval=1.0)
        target_noise = target_noise * jnp.array([1.0, 1.0, 0.5]) * params.env.target_noise_m
        target = base_target + target_noise

        position = target + jax.random.uniform(p_key, (3,), minval=-1.0, maxval=1.0) * jnp.array(
            [
                params.env.init_position_noise_m,
                params.env.init_position_noise_m,
                0.5 * params.env.init_position_noise_m,
            ]
        )
    velocity = jax.random.normal(v_key, (3,)) * params.env.init_velocity_noise_mps
    previous_action = jnp.zeros((ACTION_DIM,), dtype=jnp.float32)
    state = EnvState(
        position=position,
        velocity=velocity,
        target=target,
        previous_action=previous_action,
        step_count=jnp.array(0, dtype=jnp.int32),
        invalid_count=jnp.array(0, dtype=jnp.int32),
        done=jnp.array(False),
        key=key,
    )
    return state, observation_from_state(state)


def _done_reason_code(
    out_of_bounds: jax.Array,
    too_fast: jax.Array,
    invalid: jax.Array,
    timeout: jax.Array,
    action_bad: jax.Array,
) -> jax.Array:
    return jnp.select(
        [out_of_bounds, too_fast, invalid, action_bad, timeout],
        [1, 2, 3, 4, 5],
        default=0,
    ).astype(jnp.int32)


def step_env(state: EnvState, raw_action: jax.Array, params: EnvParams) -> StepOutput:
    key, dropout_key, obs_p_key, obs_v_key = jax.random.split(state.key, 4)
    action_nan = ~jnp.all(jnp.isfinite(raw_action))
    raw_action = jnp.nan_to_num(raw_action, nan=0.0, posinf=1.0, neginf=-1.0)

    filtered_action, throttle, gimbal_angles, safety_state = apply_action_safety(
        raw_action,
        state.previous_action,
        params.limits,
        params.safety,
    )
    aero_force, fan_forces, ball_air_speeds = compute_aero_force(
        state.position,
        state.velocity,
        throttle,
        params.aero,
        gimbal_angles=gimbal_angles,
    )
    gravity_force = jnp.array([0.0, 0.0, -params.aero.mass_kg * params.aero.gravity])
    acceleration = (aero_force + gravity_force) / params.aero.mass_kg
    velocity = state.velocity + params.env.dt * acceleration
    position = state.position + params.env.dt * velocity

    estimator_valid = (
        jax.random.uniform(dropout_key) > params.env.dropout_probability
    ).astype(jnp.float32)
    invalid_count = jnp.where(estimator_valid > 0.5, 0, state.invalid_count + 1)

    noisy_position = position + jax.random.normal(obs_p_key, (3,)) * params.env.observation_noise_position_m
    noisy_velocity = velocity + jax.random.normal(obs_v_key, (3,)) * params.env.observation_noise_velocity_mps

    candidate_state = EnvState(
        position=noisy_position,
        velocity=noisy_velocity,
        target=state.target,
        previous_action=filtered_action,
        step_count=state.step_count + 1,
        invalid_count=invalid_count,
        done=jnp.array(False),
        key=key,
    )

    pos_error = position - state.target
    delta_action = filtered_action - state.previous_action
    reward_terms = {
        "position": -params.env.reward.w_p * jnp.sum(pos_error**2),
        "velocity": -params.env.reward.w_v * jnp.sum(velocity**2),
        "action": -params.env.reward.w_u * jnp.sum(filtered_action**2),
        "delta_action": -params.env.reward.w_delta_u * jnp.sum(delta_action**2),
        "alive": jnp.asarray(params.env.reward.alive_bonus),
    }

    out_of_bounds = (
        (jnp.abs(position[0]) > params.env.workspace_xy_limit_m)
        | (jnp.abs(position[1]) > params.env.workspace_xy_limit_m)
        | (position[2] < params.env.workspace_z_min_m)
        | (position[2] > params.env.workspace_z_max_m)
    )
    too_fast = jnp.linalg.norm(velocity) > params.env.max_speed_mps
    invalid = invalid_count > params.env.max_invalid_frames
    timeout = candidate_state.step_count >= params.env.episode_length
    action_bad = action_nan
    done = out_of_bounds | too_fast | invalid | timeout | action_bad
    done_reason = _done_reason_code(out_of_bounds, too_fast, invalid, timeout, action_bad)

    terminal = -params.env.reward.terminal_penalty * done.astype(jnp.float32)
    reward = sum(reward_terms.values()) + terminal
    next_state = candidate_state._replace(done=done)
    observation = observation_from_state(next_state, estimator_valid)
    info = {
        "reward_position": reward_terms["position"],
        "reward_velocity": reward_terms["velocity"],
        "reward_action": reward_terms["action"],
        "reward_delta_action": reward_terms["delta_action"],
        "reward_alive": reward_terms["alive"],
        "reward_terminal": terminal,
        "done_reason": done_reason,
        "estimator_valid": estimator_valid,
        "action_filtered": filtered_action,
        "throttle": throttle,
        "gimbal_angles": gimbal_angles,
        "ball_air_speed_mps": ball_air_speeds,
        "fan_forces": fan_forces,
        "aero_force": aero_force,
        "safety_state": safety_state,
    }
    return StepOutput(next_state, observation, reward.astype(jnp.float32), done, info)
