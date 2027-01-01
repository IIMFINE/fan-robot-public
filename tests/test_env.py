from __future__ import annotations

import jax
import jax.numpy as jnp

from fan_robot_rl_train.envs.jax_env import ACTION_DIM, EnvParams, reset_env, step_env
from fan_robot_rl_train.safety.action import (
    GIMBAL_DIM,
    THROTTLE_DIM,
    ActionLimits,
    SafetyConfig,
    apply_action_safety,
)

# 观测维度 = 3 (pos err) + 3 (vel) + ACTION_DIM (prev_action) + 3 (target) + 1 (cov)
OBS_DIM = 3 + 3 + ACTION_DIM + 3 + 1


def test_reset_observation_shape() -> None:
    state, obs = reset_env(jax.random.PRNGKey(0), EnvParams())
    assert state.position.shape == (3,)
    assert state.previous_action.shape == (ACTION_DIM,)
    assert obs.shape == (OBS_DIM,)


def test_step_returns_finite_values() -> None:
    state, _ = reset_env(jax.random.PRNGKey(1), EnvParams())
    out = step_env(state, jnp.zeros((ACTION_DIM,)), EnvParams())
    assert out.observation.shape == (OBS_DIM,)
    assert jnp.isfinite(out.reward)
    assert out.info["throttle"].shape == (THROTTLE_DIM,)
    assert jnp.allclose(out.info["throttle"], jnp.full((THROTTLE_DIM,), 0.3))
    assert out.info["ball_air_speed_mps"].shape == (THROTTLE_DIM,)
    assert out.info["fan_forces"].shape == (THROTTLE_DIM, 3)
    assert out.info["gimbal_angles"].shape == (THROTTLE_DIM, 2)
    assert jnp.allclose(out.info["gimbal_angles"], 0.0)


def test_normalized_zero_maps_to_neutral_throttle() -> None:
    limits = ActionLimits(throttle_min=0.0, throttle_neutral=0.3, throttle_max=1.0)
    safety = SafetyConfig(lowpass_alpha=1.0, max_throttle_delta=1.0, max_gimbal_delta_rad=10.0)
    previous = jnp.zeros((ACTION_DIM,))

    _, throttle, gimbal, _ = apply_action_safety(jnp.zeros((ACTION_DIM,)), previous, limits, safety)

    assert jnp.allclose(throttle, jnp.full((THROTTLE_DIM,), 0.3))
    assert jnp.allclose(gimbal, jnp.zeros((THROTTLE_DIM, 2)))


def test_action_limits_keep_full_throttle_range() -> None:
    limits = ActionLimits(throttle_min=0.0, throttle_neutral=0.3, throttle_max=1.0)
    safety = SafetyConfig(lowpass_alpha=1.0, max_throttle_delta=1.0, max_gimbal_delta_rad=10.0)

    raw = jnp.zeros((ACTION_DIM,))
    raw = raw.at[:THROTTLE_DIM].set(jnp.array([-1.0, 0.0, 1.0]))
    _, throttle, _, _ = apply_action_safety(
        raw,
        jnp.zeros((ACTION_DIM,)),
        limits,
        safety,
    )

    assert jnp.allclose(throttle, jnp.array([0.0, 0.3, 1.0]))


def test_gimbal_action_changes_jet_direction() -> None:
    """gimbal action 写满时，三风扇推力方向应明显偏离默认 base 方向。"""
    limits = ActionLimits()
    safety = SafetyConfig(lowpass_alpha=1.0, max_throttle_delta=1.0, max_gimbal_delta_rad=10.0)

    raw = jnp.zeros((ACTION_DIM,))
    # 全部 α=+1, β=+1 → 每个风扇都偏到限幅
    raw = raw.at[THROTTLE_DIM:].set(jnp.ones((GIMBAL_DIM,)))
    _, _, gimbal, _ = apply_action_safety(raw, jnp.zeros((ACTION_DIM,)), limits, safety)
    assert gimbal.shape == (THROTTLE_DIM, 2)
    assert jnp.allclose(gimbal[:, 0], limits.gimbal_alpha_max_rad)
    assert jnp.allclose(gimbal[:, 1], limits.gimbal_beta_max_rad)
