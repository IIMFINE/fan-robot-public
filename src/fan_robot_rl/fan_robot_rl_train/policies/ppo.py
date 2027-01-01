from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import NamedTuple

import jax
import jax.numpy as jnp
import numpy as np
import optax

from fan_robot_rl_train.envs.jax_env import EnvParams, EnvState, reset_env, step_env
from fan_robot_rl_train.policies.networks import (
    ActorCriticParams,
    apply_actor_critic,
    gaussian_entropy,
    gaussian_log_prob,
    init_actor_critic,
)


class TrainState(NamedTuple):
    params: ActorCriticParams
    opt_state: optax.OptState
    key: jax.Array


class Rollout(NamedTuple):
    observations: jax.Array
    actions: jax.Array
    log_probs: jax.Array
    rewards: jax.Array
    dones: jax.Array
    values: jax.Array
    final_observation: jax.Array
    final_done: jax.Array


@dataclass(frozen=True)
class PPOConfig:
    total_updates: int = 20
    num_envs: int = 64
    rollout_steps: int = 128
    update_epochs: int = 4
    minibatches: int = 4
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_epsilon: float = 0.2
    entropy_coef: float = 0.01
    value_coef: float = 0.5
    max_grad_norm: float = 0.5
    learning_rate: float = 3e-4
    hidden_sizes: tuple[int, ...] = (128, 128)
    seed: int = 0
    log_every: int = 1


def make_train_state(config: PPOConfig, observation_dim: int, action_dim: int) -> TrainState:
    key = jax.random.PRNGKey(config.seed)
    key, init_key = jax.random.split(key)
    params = init_actor_critic(init_key, observation_dim, action_dim, config.hidden_sizes)
    optimizer = optax.chain(
        optax.clip_by_global_norm(config.max_grad_norm),
        optax.adam(config.learning_rate),
    )
    return TrainState(params=params, opt_state=optimizer.init(params), key=key)


def reset_vectorized(key: jax.Array, num_envs: int, env_params: EnvParams) -> tuple[EnvState, jax.Array]:
    keys = jax.random.split(key, num_envs)
    return jax.vmap(reset_env, in_axes=(0, None))(keys, env_params)


def _sample_action(
    params: ActorCriticParams,
    observation: jax.Array,
    key: jax.Array,
) -> tuple[jax.Array, jax.Array, jax.Array]:
    mean, log_std, value = apply_actor_critic(params, observation)
    noise = jax.random.normal(key, mean.shape)
    action = mean + jnp.exp(log_std) * noise
    log_prob = gaussian_log_prob(action, mean, log_std)
    return action, log_prob, value


def collect_rollout(
    train_state: TrainState,
    env_state: EnvState,
    observation: jax.Array,
    env_params: EnvParams,
    rollout_steps: int,
) -> tuple[TrainState, EnvState, jax.Array, Rollout, dict[str, jax.Array]]:
    num_envs = observation.shape[0]

    def one_step(carry, _):
        state, obs, key = carry
        key, action_key, reset_key = jax.random.split(key, 3)
        action_keys = jax.random.split(action_key, num_envs)
        actions, log_probs, values = jax.vmap(_sample_action, in_axes=(None, 0, 0))(
            train_state.params,
            obs,
            action_keys,
        )
        step_out = jax.vmap(step_env, in_axes=(0, 0, None))(state, actions, env_params)
        reset_keys = jax.random.split(reset_key, num_envs)
        reset_state, reset_obs = jax.vmap(reset_env, in_axes=(0, None))(reset_keys, env_params)
        next_state = jax.tree_util.tree_map(
            lambda new, reset: jnp.where(
                step_out.done.reshape((step_out.done.shape[0],) + (1,) * (new.ndim - 1)),
                reset,
                new,
            ),
            step_out.state,
            reset_state,
        )
        next_obs = jnp.where(step_out.done[:, None], reset_obs, step_out.observation)
        transition = (
            obs,
            actions,
            log_probs,
            step_out.reward,
            step_out.done.astype(jnp.float32),
            values,
            step_out.info["done_reason"],
        )
        return (next_state, next_obs, key), transition

    (env_state, observation, key), transitions = jax.lax.scan(
        one_step,
        (env_state, observation, train_state.key),
        None,
        length=rollout_steps,
    )
    observations, actions, log_probs, rewards, dones, values, done_reasons = transitions
    _, _, final_values = apply_actor_critic(train_state.params, observation)
    rollout = Rollout(
        observations=observations,
        actions=actions,
        log_probs=log_probs,
        rewards=rewards,
        dones=dones,
        values=values,
        final_observation=observation,
        final_done=dones[-1],
    )
    metrics = {
        "mean_reward": jnp.mean(rewards),
        "episode_done_rate": jnp.mean(dones),
        "mean_done_reason": jnp.mean(done_reasons.astype(jnp.float32)),
        "final_values": final_values,
    }
    return train_state._replace(key=key), env_state, observation, rollout, metrics


def compute_gae(rollout: Rollout, final_value: jax.Array, config: PPOConfig) -> tuple[jax.Array, jax.Array]:
    rewards = rollout.rewards
    dones = rollout.dones
    values = rollout.values

    def scan_step(carry, inputs):
        next_gae, next_value = carry
        reward, done, value = inputs
        delta = reward + config.gamma * next_value * (1.0 - done) - value
        gae = delta + config.gamma * config.gae_lambda * (1.0 - done) * next_gae
        return (gae, value), gae

    _, advantages_rev = jax.lax.scan(
        scan_step,
        (jnp.zeros_like(final_value), final_value),
        (rewards[::-1], dones[::-1], values[::-1]),
    )
    advantages = advantages_rev[::-1]
    returns = advantages + values
    return advantages, returns


def _flatten_batch(x: jax.Array) -> jax.Array:
    return x.reshape((x.shape[0] * x.shape[1],) + x.shape[2:])


def update_ppo(
    train_state: TrainState,
    rollout: Rollout,
    config: PPOConfig,
) -> tuple[TrainState, dict[str, jax.Array]]:
    optimizer = optax.chain(
        optax.clip_by_global_norm(config.max_grad_norm),
        optax.adam(config.learning_rate),
    )
    _, _, final_value = apply_actor_critic(train_state.params, rollout.final_observation)
    advantages, returns = compute_gae(rollout, final_value, config)
    advantages = (advantages - jnp.mean(advantages)) / (jnp.std(advantages) + 1e-8)

    batch = {
        "observations": _flatten_batch(rollout.observations),
        "actions": _flatten_batch(rollout.actions),
        "log_probs": _flatten_batch(rollout.log_probs),
        "advantages": _flatten_batch(advantages),
        "returns": _flatten_batch(returns),
        "values": _flatten_batch(rollout.values),
    }
    batch_size = batch["observations"].shape[0]
    minibatch_size = batch_size // config.minibatches

    def loss_fn(params: ActorCriticParams, minibatch: dict[str, jax.Array]) -> tuple[jax.Array, dict[str, jax.Array]]:
        mean, log_std, values = apply_actor_critic(params, minibatch["observations"])
        new_log_probs = gaussian_log_prob(minibatch["actions"], mean, log_std)
        entropy = gaussian_entropy(log_std)
        ratio = jnp.exp(new_log_probs - minibatch["log_probs"])
        unclipped = ratio * minibatch["advantages"]
        clipped = jnp.clip(ratio, 1.0 - config.clip_epsilon, 1.0 + config.clip_epsilon) * minibatch[
            "advantages"
        ]
        policy_loss = -jnp.mean(jnp.minimum(unclipped, clipped))
        value_loss = jnp.mean((minibatch["returns"] - values) ** 2)
        entropy_loss = -jnp.mean(entropy)
        total = policy_loss + config.value_coef * value_loss + config.entropy_coef * entropy_loss
        approx_kl = 0.5 * jnp.mean((new_log_probs - minibatch["log_probs"]) ** 2)
        return total, {
            "policy_loss": policy_loss,
            "value_loss": value_loss,
            "entropy": jnp.mean(entropy),
            "approx_kl": approx_kl,
            "total_loss": total,
        }

    def epoch_step(carry, _):
        state, key = carry
        key, perm_key = jax.random.split(key)
        permutation = jax.random.permutation(perm_key, batch_size)

        def mb_step(inner_state: TrainState, mb_index: jax.Array):
            idx = jax.lax.dynamic_slice(permutation, (mb_index * minibatch_size,), (minibatch_size,))
            minibatch = {name: values[idx] for name, values in batch.items()}
            (loss, metrics), grads = jax.value_and_grad(loss_fn, has_aux=True)(inner_state.params, minibatch)
            updates, opt_state = optimizer.update(grads, inner_state.opt_state, inner_state.params)
            params = optax.apply_updates(inner_state.params, updates)
            return inner_state._replace(params=params, opt_state=opt_state), metrics | {"loss": loss}

        state, metrics = jax.lax.scan(mb_step, state, jnp.arange(config.minibatches))
        return (state, key), jax.tree_util.tree_map(jnp.mean, metrics)

    (train_state, key), metrics = jax.lax.scan(
        epoch_step,
        (train_state, train_state.key),
        None,
        length=config.update_epochs,
    )
    metrics = jax.tree_util.tree_map(jnp.mean, metrics)
    return train_state._replace(key=key), metrics


collect_rollout_jit = jax.jit(collect_rollout, static_argnames=("env_params", "rollout_steps"))
update_ppo_jit = jax.jit(update_ppo, static_argnames=("config",))


def save_policy(path: str | Path, params: ActorCriticParams, metadata: dict[str, object] | None = None) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    arrays: dict[str, np.ndarray] = {}
    for prefix, mlp in (("policy", params.policy), ("value", params.value)):
        for index, weight in enumerate(mlp.weights):
            arrays[f"{prefix}_w_{index}"] = np.asarray(weight)
        for index, bias in enumerate(mlp.biases):
            arrays[f"{prefix}_b_{index}"] = np.asarray(bias)
    arrays["log_std"] = np.asarray(params.log_std)
    if metadata:
        arrays["metadata"] = np.asarray(str(metadata))
    np.savez(path, **arrays)


def load_policy(path: str | Path) -> ActorCriticParams:
    from fan_robot_rl_train.policies.networks import MLPParams

    data = np.load(path, allow_pickle=False)

    def load_mlp(prefix: str) -> MLPParams:
        weights = []
        biases = []
        index = 0
        while f"{prefix}_w_{index}" in data:
            weights.append(jnp.asarray(data[f"{prefix}_w_{index}"]))
            biases.append(jnp.asarray(data[f"{prefix}_b_{index}"]))
            index += 1
        if not weights:
            raise ValueError(f"No {prefix} layers found in {path}")
        return MLPParams(tuple(weights), tuple(biases))

    return ActorCriticParams(
        policy=load_mlp("policy"),
        value=load_mlp("value"),
        log_std=jnp.asarray(data["log_std"]),
    )
