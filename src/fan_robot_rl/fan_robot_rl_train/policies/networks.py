from __future__ import annotations

from typing import NamedTuple

import jax
import jax.numpy as jnp


class MLPParams(NamedTuple):
    weights: tuple[jax.Array, ...]
    biases: tuple[jax.Array, ...]


class ActorCriticParams(NamedTuple):
    policy: MLPParams
    value: MLPParams
    log_std: jax.Array


def _init_layer(key: jax.Array, in_dim: int, out_dim: int, scale: float) -> tuple[jax.Array, jax.Array]:
    weight_key, _ = jax.random.split(key)
    limit = scale * jnp.sqrt(6.0 / (in_dim + out_dim))
    weight = jax.random.uniform(weight_key, (in_dim, out_dim), minval=-limit, maxval=limit)
    bias = jnp.zeros((out_dim,))
    return weight, bias


def init_mlp(
    key: jax.Array,
    input_dim: int,
    hidden_sizes: tuple[int, ...],
    output_dim: int,
    output_scale: float = 0.01,
) -> MLPParams:
    dims = (input_dim, *hidden_sizes, output_dim)
    keys = jax.random.split(key, len(dims) - 1)
    layers = []
    for index, (layer_key, in_dim, out_dim) in enumerate(zip(keys, dims[:-1], dims[1:])):
        scale = output_scale if index == len(dims) - 2 else 1.0
        layers.append(_init_layer(layer_key, in_dim, out_dim, scale))
    weights, biases = zip(*layers)
    return MLPParams(tuple(weights), tuple(biases))


def apply_mlp(params: MLPParams, x: jax.Array) -> jax.Array:
    out = x
    for weight, bias in zip(params.weights[:-1], params.biases[:-1]):
        out = jnp.tanh(out @ weight + bias)
    return out @ params.weights[-1] + params.biases[-1]


def init_actor_critic(
    key: jax.Array,
    observation_dim: int,
    action_dim: int,
    hidden_sizes: tuple[int, ...] = (128, 128),
    init_log_std: float = -1.0,
) -> ActorCriticParams:
    policy_key, value_key = jax.random.split(key)
    return ActorCriticParams(
        policy=init_mlp(policy_key, observation_dim, hidden_sizes, action_dim, output_scale=0.01),
        value=init_mlp(value_key, observation_dim, hidden_sizes, 1, output_scale=1.0),
        log_std=jnp.ones((action_dim,)) * init_log_std,
    )


def apply_actor_critic(params: ActorCriticParams, observation: jax.Array) -> tuple[jax.Array, jax.Array, jax.Array]:
    mean = apply_mlp(params.policy, observation)
    value = jnp.squeeze(apply_mlp(params.value, observation), axis=-1)
    log_std = jnp.broadcast_to(params.log_std, mean.shape)
    return mean, log_std, value


def gaussian_log_prob(action: jax.Array, mean: jax.Array, log_std: jax.Array) -> jax.Array:
    std = jnp.exp(log_std)
    var = std**2
    log_scale = log_std
    log_prob = -0.5 * (((action - mean) ** 2) / var + 2.0 * log_scale + jnp.log(2.0 * jnp.pi))
    return jnp.sum(log_prob, axis=-1)


def gaussian_entropy(log_std: jax.Array) -> jax.Array:
    entropy = log_std + 0.5 * jnp.log(2.0 * jnp.pi * jnp.e)
    return jnp.sum(entropy, axis=-1)
