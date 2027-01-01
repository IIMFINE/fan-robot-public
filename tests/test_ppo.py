from __future__ import annotations

import jax

from fan_robot_rl_train.envs.jax_env import ACTION_DIM, EnvParams
from fan_robot_rl_train.policies.ppo import (
    PPOConfig,
    collect_rollout_jit,
    make_train_state,
    reset_vectorized,
    update_ppo_jit,
)


def test_ppo_one_update_smoke() -> None:
    config = PPOConfig(
        total_updates=1,
        num_envs=4,
        rollout_steps=8,
        update_epochs=1,
        minibatches=2,
        hidden_sizes=(16, 16),
        seed=5,
    )
    env_params = EnvParams()
    env_state, obs = reset_vectorized(jax.random.PRNGKey(0), config.num_envs, env_params)
    train_state = make_train_state(config, obs.shape[-1], ACTION_DIM)
    train_state, env_state, obs, rollout, _ = collect_rollout_jit(
        train_state,
        env_state,
        obs,
        env_params,
        config.rollout_steps,
    )
    train_state, metrics = update_ppo_jit(train_state, rollout, config)
    assert train_state.params.log_std.shape == (ACTION_DIM,)
    assert "policy_loss" in metrics
