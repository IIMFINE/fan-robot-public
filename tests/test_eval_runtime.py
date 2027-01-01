from __future__ import annotations

import jax
import jax.numpy as jnp

from fan_robot_rl_train.envs.jax_env import EnvParams, reset_env
from fan_robot_rl_eval.runtime import inject_latest_ball_position


class PositionSubscriber:
    def __init__(self, position) -> None:
        self._position = position

    def latest_position(self):
        return self._position


def test_latest_ball_position_replaces_policy_position_observation() -> None:
    state, observation = reset_env(jax.random.PRNGKey(0), EnvParams())
    position = jnp.array([0.01, -0.02, 0.17], dtype=jnp.float32)

    updated_state, updated_observation = inject_latest_ball_position(
        state,
        observation,
        PositionSubscriber(position),
    )

    assert jnp.allclose(updated_state.position, position)
    assert jnp.allclose(updated_observation[:3], position - state.target)


def test_missing_ball_position_preserves_state_and_observation() -> None:
    state, observation = reset_env(jax.random.PRNGKey(1), EnvParams())

    updated_state, updated_observation = inject_latest_ball_position(
        state,
        observation,
        PositionSubscriber(None),
    )

    assert updated_state is state
    assert updated_observation is observation
