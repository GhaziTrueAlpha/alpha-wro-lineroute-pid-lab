#!/usr/bin/env python3
"""Command-line entry point for LineRoute PID Autotune Lab."""
from __future__ import annotations

import argparse
import json
import math

from lineroute.simulation import Profile
from lineroute.track import Track
from lineroute.tuner import DEFAULT_SEEDS, evaluate_gains, tune


def make_seeds(count):
    count = int(count)
    if count < 1 or count > 5:
        raise ValueError("seeds must be between 1 and 5")
    return tuple(7 + 12 * index for index in range(count))


def parse_gains(text):
    parts = [part.strip() for part in str(text).split(",")]
    if len(parts) != 3 or any(not part for part in parts):
        raise ValueError("gains must be KP,KI,KD (for example 3.0,0.1,0.2)")
    try:
        values = tuple(float(part) for part in parts)
    except ValueError as exc:
        raise ValueError("gains must be numeric KP,KI,KD values") from exc
    if any(not math.isfinite(value) or value < 0.0 for value in values):
        raise ValueError("gains must be finite and non-negative")
    return tuple(round(value, 3) for value in values)


def format_report(track, result, fixed=False):
    mode = "Fixed gains" if fixed else "Auto-tuned gains"
    lines = [
        f"Route: {track.length:.2f} m | {len(track.gaps)} line gaps | {len(result.seeds)} noise seeds | start offset {result.start_offset:.2f} m",
        f"{mode}: Kp={result.kp:.3f} Ki={result.ki:.3f} Kd={result.kd:.3f}",
        f"Robust score {result.score:.3f} | mean |e| {result.mean_abs_error:.4f} m | RMS {result.rms_error:.4f} m | max {result.max_abs_error:.4f} m | all complete: {result.completed}",
        "  seed  done   time(s)  mean(m)  max(m)  lost(s)  score",
    ]
    for seed, item in zip(result.seeds, result.runs):
        lines.append(
            f"  {seed:>4}  {str(item.completed):<5}  {item.time:>6.2f}  {item.mean_abs_error:>7.4f}  "
            f"{item.max_abs_error:>6.3f}  {item.lost_time:>6.2f}  {item.score:>6.3f}"
        )
    lines.extend(["", "Pybricks config snippet (paste over GAINS in robot/pybricks_line_follower.py):", result.config_snippet().rstrip()])
    return "\n".join(lines)


def build_parser():
    parser = argparse.ArgumentParser(
        description="Simulate and autotune a WRO RoboMission line-following PID controller offline."
    )
    parser.add_argument("--gains", metavar="KP,KI,KD", help="evaluate fixed gains instead of autotuning")
    parser.add_argument("--seeds", type=int, default=len(DEFAULT_SEEDS), help="number of deterministic noise seeds (1-5)")
    parser.add_argument("--start-offset", type=float, default=0.06, help="initial lateral offset in metres (max 0.5)")
    parser.add_argument("--json", action="store_true", help="emit JSON instead of a text table")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        seeds = make_seeds(args.seeds)
        track = Track.default_route()
        if args.gains is not None:
            kp, ki, kd = parse_gains(args.gains)
            result = evaluate_gains(track, kp, ki, kd, profile=Profile(), seeds=seeds, start_offset=args.start_offset)
        else:
            result = tune(track, profile=Profile(), seeds=seeds, start_offset=args.start_offset)
    except (TypeError, ValueError) as exc:
        parser.error(str(exc))
    if args.json:
        print(json.dumps(result.to_dict(), indent=2))
    else:
        print(format_report(track, result, fixed=args.gains is not None))
    return 0 if result.completed else 1


if __name__ == "__main__":
    raise SystemExit(main())
