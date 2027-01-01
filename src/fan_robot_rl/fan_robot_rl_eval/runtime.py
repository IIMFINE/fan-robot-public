"""Runtime helpers that apply external eval inputs to policy observations."""

from __future__ import annotations

from typing import Protocol

import jax
import jax.numpy as jnp
import numpy as np

from fan_robot_rl_train.envs.jax_env import EnvState, observation_from_state


class BallPositionSource(Protocol):
    def latest_position(self) -> np.ndarray | None: ...


def inject_latest_ball_position(
    state: EnvState,
    observation: jax.Array,
    position_subscriber: BallPositionSource | None,
) -> tuple[EnvState, jax.Array]:
    """Replace the state position and policy observation with the latest Zenoh sample."""
    if position_subscriber is None:
        return state, observation

    position = position_subscriber.latest_position()
    if position is None:
        return state, observation

    state = state._replace(position=jnp.asarray(position, dtype=jnp.float32))
    return state, observation_from_state(state)
