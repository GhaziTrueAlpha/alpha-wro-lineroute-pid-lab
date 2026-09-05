#!/usr/bin/env python3
"""Command-line entry point for LineRoute PID Autotune Lab."""
from __future__ import annotations

import argparse
import json

from lineroute.track import Track
from lineroute.tuner import evaluate_gains, tune


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Simulate and autotune a WRO RoboMission line-following PID controller offline."
    )
    parser.add_argument("--gains", metavar="KP,KI,KD", help="evaluate fixed gains instead of autotuning")
    parser.add_argument("--seeds", type=int, default=3, help="number of deterministic noise seeds (1-5)")
    parser.add_argument("--start-offset", type=float, default=0.06, help="initial lateral offset in metres")
    parser.add_argument("--json", action="store_true", help="emit JSON instead of a text table")
    args = parser.parse_args(argv)
    seeds = tuple(7 + 12 * index for index in range(args.seeds))
    track = Track.default_route()
    if args.gains:
        kp, ki, kd = (float(part) for part in args.gains.split(","))
        result = evaluate_gains(track, kp, ki, kd, seeds=seeds, start_offset=args.start_offset)
    else:
        result = tune(track, seeds=seeds, start_offset=args.start_offset)
    if args.json:
        print(json.dumps(result.to_dict(), indent=2))
    else:
        print(f"Best gains: Kp={result.kp:.3f} Ki={result.ki:.3f} Kd={result.kd:.3f}")
        print(f"Score {result.score:.3f} | mean |e| {result.mean_abs_error:.4f} m | all complete: {result.completed}")
        print(result.config_snippet())
    return 0 if result.completed else 1


if __name__ == "__main__":
    raise SystemExit(main())
