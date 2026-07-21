"""Multi-seed PID gain evaluation and autotuning."""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, replace

from .pid import PIDController
from .simulation import Profile, RunResult, run
from .track import Track

DEFAULT_SEEDS = (7, 19, 31)
DEFAULT_START_OFFSET = 0.06
COARSE_KP = (1.4, 2.0, 2.6, 3.2)
COARSE_KI = (0.0, 0.2, 0.4)
COARSE_KD = (0.0, 0.15, 0.3)


@dataclass(frozen=True)
class TuneResult:
    kp: float
    ki: float
    kd: float
    score: float
    mean_abs_error: float
    rms_error: float
    max_abs_error: float
    completed: bool
    runs: tuple[RunResult, ...]
    seeds: tuple[int, ...]
    start_offset: float

    @property
    def average_time(self):
        return statistics.fmean(item.time for item in self.runs)

    @property
    def worst_time(self):
        return max(item.time for item in self.runs)

    def config_snippet(self):
        lines = [
            "# Auto-tuned with LineRoute PID Autotune Lab",
            "# score=%.3f mean_abs_error=%.4f m over %d seeded runs" % (self.score, self.mean_abs_error, len(self.runs)),
            "GAINS = {",
            '    "kp": %.3f,' % self.kp,
            '    "ki": %.3f,' % self.ki,
            '    "kd": %.3f,' % self.kd,
            "}",
        ]
        return "\n".join(lines) + "\n"

    def to_dict(self):
        return {
            "kp": self.kp,
            "ki": self.ki,
            "kd": self.kd,
            "score": round(self.score, 6),
            "mean_abs_error": round(self.mean_abs_error, 6),
            "rms_error": round(self.rms_error, 6),
            "max_abs_error": round(self.max_abs_error, 6),
            "completed": self.completed,
            "seeds": list(self.seeds),
            "start_offset": self.start_offset,
            "runs": [item.to_dict() for item in self.runs],
            "config_snippet": self.config_snippet(),
        }


def _validate_seeds(seeds):
    try:
        seed_tuple = tuple(int(seed) for seed in seeds)
    except (TypeError, ValueError) as exc:
        raise ValueError("seeds must be integers") from exc
    if not seed_tuple:
        raise ValueError("at least one seed is required")
    if len(seed_tuple) > 5:
        raise ValueError("at most 5 seeds are supported")
    if len(set(seed_tuple)) != len(seed_tuple):
        raise ValueError("seeds must be unique")
    return seed_tuple


def _validate_start_offset(start_offset):
    value = float(start_offset)
    if not math.isfinite(value) or abs(value) > 0.5:
        raise ValueError("start_offset must be finite and within 0.5 m")
    return value


def evaluate_gains(track, kp, ki, kd, profile=None, seeds=DEFAULT_SEEDS, start_offset=DEFAULT_START_OFFSET):
    if not isinstance(track, Track):
        raise TypeError("track must be a Track")
    values = {"kp": float(kp), "ki": float(ki), "kd": float(kd)}
    for name, value in values.items():
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} must be finite and non-negative")
    offset = _validate_start_offset(start_offset)
    base = profile if profile is not None else Profile()
    if not isinstance(base, Profile):
        raise TypeError("profile must be a Profile")
    seed_tuple = _validate_seeds(seeds)
    kp, ki, kd = round(values["kp"], 3), round(values["ki"], 3), round(values["kd"], 3)
    runs = tuple(run(track, PIDController(kp, ki, kd), replace(base, seed=seed, start_offset=offset)) for seed in seed_tuple)
    average_score = statistics.fmean(item.score for item in runs)
    worst_score = max(item.score for item in runs)
    return TuneResult(
        kp=kp,
        ki=ki,
        kd=kd,
        score=average_score + 0.5 * worst_score,
        mean_abs_error=statistics.fmean(item.mean_abs_error for item in runs),
        rms_error=statistics.fmean(item.rms_error for item in runs),
        max_abs_error=max(item.max_abs_error for item in runs),
        completed=all(item.completed for item in runs),
        runs=runs,
        seeds=seed_tuple,
        start_offset=offset,
    )


def _rank(result):
    return (0 if result.completed else 1, round(result.score, 9), result.kp, result.ki, result.kd)


def tune(track, profile=None, seeds=DEFAULT_SEEDS, start_offset=DEFAULT_START_OFFSET):
    if not isinstance(track, Track):
        raise TypeError("track must be a Track")
    seed_tuple = _validate_seeds(seeds)
    offset = _validate_start_offset(start_offset)
    cache = {}

    def evaluate(kp, ki, kd):
        key = (round(max(0.0, kp), 3), round(max(0.0, ki), 3), round(max(0.0, kd), 3))
        if key not in cache:
            cache[key] = evaluate_gains(track, key[0], key[1], key[2], profile=profile, seeds=seed_tuple, start_offset=offset)
        return cache[key]

    best = None
    for kp in COARSE_KP:
        for ki in COARSE_KI:
            for kd in COARSE_KD:
                candidate = evaluate(kp, ki, kd)
                if best is None or _rank(candidate) < _rank(best):
                    best = candidate
    center = best
    for delta_kp in (-0.15, 0.0, 0.15):
        for delta_ki in (-0.1, 0.0, 0.1):
            for delta_kd in (-0.075, 0.0, 0.075):
                candidate = evaluate(center.kp + delta_kp, center.ki + delta_ki, center.kd + delta_kd)
                if _rank(candidate) < _rank(best):
                    best = candidate
    return best
