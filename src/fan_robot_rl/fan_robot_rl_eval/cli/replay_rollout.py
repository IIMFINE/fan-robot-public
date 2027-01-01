#!/usr/bin/env python3
from __future__ import annotations

import argparse


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--rollout", required=True)
    parser.add_argument("--output", default=None)
    parser.add_argument("--animate", action="store_true")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--force-scale", type=float, default=1.5)
    parser.add_argument("--final-only", action="store_true")
    parser.add_argument("--elev", type=float, default=None)
    parser.add_argument("--azim", type=float, default=None)
    parser.add_argument("--web", action="store_true")
    parser.add_argument("--web-host", default="0.0.0.0")
    parser.add_argument("--web-port", type=int, default=8988)
    return parser.parse_args()


def configure_webagg(host: str, port: int) -> None:
    import matplotlib

    matplotlib.use("WebAgg")
    matplotlib.rcParams["webagg.address"] = host
    matplotlib.rcParams["webagg.port"] = port
    matplotlib.rcParams["webagg.port_retries"] = 1
    matplotlib.rcParams["webagg.open_in_browser"] = False


def main() -> None:
    args = parse_args()
    if args.web:
        configure_webagg(args.web_host, args.web_port)

    from fan_robot_rl_eval.visualization.replay import animate_rollout, plot_rollout

    if args.animate:
        output = animate_rollout(
            args.rollout,
            args.output,
            fps=args.fps,
            stride=args.stride,
            force_scale=args.force_scale,
            elev=args.elev,
            azim=args.azim,
        )
    else:
        output = plot_rollout(
            args.rollout,
            args.output,
            final_only=args.final_only,
            elev=args.elev,
            azim=args.azim,
        )
    if output is not None:
        print(output)


if __name__ == "__main__":
    main()
