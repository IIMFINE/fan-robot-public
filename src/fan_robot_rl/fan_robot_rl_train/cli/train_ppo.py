#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
from pathlib import Path

import jax
import numpy as np

from fan_robot_rl_train.config import load_config
from fan_robot_rl_train.envs.jax_env import ACTION_DIM
from fan_robot_rl_train.policies.ppo import (
    collect_rollout_jit,
    make_train_state,
    reset_vectorized,
    save_policy,
    update_ppo_jit,
)
from fan_robot_rl_train.cli.common import env_params_from_config, ppo_config_from_config


METRIC_FIELDS = (
    "update",
    "mean_reward",
    "done_rate",
    "policy_loss",
    "value_loss",
    "entropy",
    "approx_kl",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="src/fan_robot_rl/configs/train/ppo.toml")
    parser.add_argument("--run-dir", default=None)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = load_config(args.config)
    env_params = env_params_from_config(config)
    ppo_config = ppo_config_from_config(config)

    run_dir = Path(args.run_dir or config.get("run", {}).get("dir", "runs/ppo"))
    run_dir.mkdir(parents=True, exist_ok=True)
    save_every = int(config.get("run", {}).get("save_every", 10))
    (run_dir / "config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")

    reset_key = jax.random.PRNGKey(ppo_config.seed + 10_000)
    env_state, observation = reset_vectorized(reset_key, ppo_config.num_envs, env_params)
    train_state = make_train_state(ppo_config, observation.shape[-1], ACTION_DIM)

    history: list[dict[str, float]] = []
    for update in range(1, ppo_config.total_updates + 1):
        train_state, env_state, observation, rollout, rollout_metrics = collect_rollout_jit(
            train_state,
            env_state,
            observation,
            env_params,
            ppo_config.rollout_steps,
        )
        train_state, update_metrics = update_ppo_jit(train_state, rollout, ppo_config)

        metrics = {
            "update": float(update),
            "mean_reward": float(rollout_metrics["mean_reward"]),
            "done_rate": float(rollout_metrics["episode_done_rate"]),
            "policy_loss": float(update_metrics["policy_loss"]),
            "value_loss": float(update_metrics["value_loss"]),
            "entropy": float(update_metrics["entropy"]),
            "approx_kl": float(update_metrics["approx_kl"]),
        }
        history.append(metrics)
        if update % ppo_config.log_every == 0:
            print(json.dumps(metrics, sort_keys=True), flush=True)
        if update % save_every == 0 or update == ppo_config.total_updates:
            save_policy(run_dir / "latest_policy.npz", train_state.params, {"update": update})
            np.savez(
                run_dir / "train_metrics.npz",
                history=np.asarray(
                    [[row[field] for field in METRIC_FIELDS] for row in history],
                    dtype=np.float32,
                ),
                fields=np.asarray(METRIC_FIELDS),
            )


if __name__ == "__main__":
    main()
