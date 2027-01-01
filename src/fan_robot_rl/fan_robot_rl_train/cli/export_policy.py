#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path

from fan_robot_rl_train.policies.ppo import load_policy, save_policy


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--output", required=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    params = load_policy(args.checkpoint)
    save_policy(Path(args.output), params, {"source": args.checkpoint, "format": "npz_actor_critic"})
    print(args.output)


if __name__ == "__main__":
    main()
