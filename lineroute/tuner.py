"""Multi-seed PID gain evaluation and autotuning."""
from __future__ import annotations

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


def evaluate_gains(track, kp, ki, kd, profile=None, seeds=DEFAULT_SEEDS, start_offset=DEFAULT_START_OFFSET):
    base = profile if profile is not None else Profile()
    kp, ki, kd = round(float(kp), 3), round(float(ki), 3), round(float(kd), 3)
    runs = tuple(run(track, PIDController(kp, ki, kd), replace(base, seed=seed, start_offset=start_offset)) for seed in seeds)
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
        seeds=tuple(seeds),
        start_offset=start_offset,
    )


def _rank(result):
    return (0 if result.completed else 1, round(result.score, 9), result.kp, result.ki, result.kd)


def tune(track, profile=None, seeds=DEFAULT_SEEDS, start_offset=DEFAULT_START_OFFSET):
    base = profile if profile is not None else Profile()
    best = None
    for kp in COARSE_KP:
        for ki in COARSE_KI:
            for kd in COARSE_KD:
                candidate = evaluate_gains(track, kp, ki, kd, profile=base, seeds=seeds, start_offset=start_offset)
                if best is None or _rank(candidate) < _rank(best):
                    best = candidate
    return best
