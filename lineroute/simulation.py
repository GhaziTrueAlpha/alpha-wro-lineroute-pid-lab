"""Deterministic line-following simulation built on Track and PIDController."""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, replace

from .pid import PIDController
from .track import Track


def _finite(value, name):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


@dataclass(frozen=True)
class Profile:
    speed: float = 0.55
    max_yaw_rate: float = 2.6
    noise: float = 0.012
    dt: float = 0.02
    max_time: float = 40.0
    end_tolerance: float = 0.07
    seed: int = 7
    start_offset: float = 0.0
    start_heading: float = 0.0

    def __post_init__(self):
        if self.speed <= 0.0:
            raise ValueError("speed must be positive")
        if self.max_yaw_rate <= 0.0:
            raise ValueError("max_yaw_rate must be positive")
        if self.noise < 0.0:
            raise ValueError("noise must be non-negative")
        if not 0.0 < self.dt <= 0.2:
            raise ValueError("dt must be in (0, 0.2] seconds")
        if self.max_time <= 0.0:
            raise ValueError("max_time must be positive")
        if self.end_tolerance <= 0.0:
            raise ValueError("end_tolerance must be positive")
        if isinstance(self.seed, bool) or not isinstance(self.seed, int):
            raise ValueError("seed must be an integer")
        if abs(self.start_offset) > 0.5:
            raise ValueError("start_offset must be within 0.5 m")
        if abs(self.start_heading) > math.pi:
            raise ValueError("start_heading must be within pi radians")
        for name in ("speed", "max_yaw_rate", "noise", "dt", "max_time", "end_tolerance", "start_offset", "start_heading"):
            _finite(getattr(self, name), name)

    def with_seed(self, seed, start_offset=None):
        return replace(self, seed=seed, start_offset=self.start_offset if start_offset is None else start_offset)


@dataclass(frozen=True)
class RunResult:
    completed: bool
    time: float
    mean_abs_error: float
    rms_error: float
    max_abs_error: float
    lost_time: float
    final_error: float
    score: float
    steps: int

    def to_dict(self):
        return {
            "completed": self.completed,
            "time": round(self.time, 4),
            "mean_abs_error": round(self.mean_abs_error, 6),
            "rms_error": round(self.rms_error, 6),
            "max_abs_error": round(self.max_abs_error, 6),
            "lost_time": round(self.lost_time, 4),
            "final_error": round(self.final_error, 6),
            "score": round(self.score, 6),
            "steps": self.steps,
        }


def _score(completed, mean_abs, rms, elapsed, lost_time, max_time):
    if completed:
        return mean_abs + 0.5 * rms + 0.02 * elapsed + 0.05 * lost_time
    return 1000.0 + 10.0 * mean_abs + min(elapsed, max_time)


def run(track, pid, profile=None):
    if not isinstance(track, Track):
        raise TypeError("track must be a Track")
    if not isinstance(pid, PIDController):
        raise TypeError("pid must be a PIDController")
    if profile is None:
        profile = Profile()
    if not isinstance(profile, Profile):
        raise TypeError("profile must be a Profile")
    pid.reset()
    rng = random.Random(profile.seed)
    x, y, heading, tangent_x, tangent_y = track.point_at(0.0)
    # Positive start_offset places the robot to the left of the route direction.
    x += -tangent_y * profile.start_offset
    y += tangent_x * profile.start_offset
    heading += profile.start_heading
    end_x, end_y = track.points[-1]
    elapsed = 0.0
    lost_time = 0.0
    errors = []
    steps = 0
    completed = False
    while elapsed < profile.max_time - 1e-12:
        projection = track.project(x, y)
        if track.in_gap(projection.along):
            steering = pid.coast(profile.dt)
            lost_time += profile.dt
        else:
            reading = projection.signed_offset
            if profile.noise > 0.0:
                reading += rng.gauss(0.0, profile.noise)
            steering = pid.update(reading, profile.dt)
        heading -= steering * profile.max_yaw_rate * profile.dt
        speed = profile.speed * max(0.35, 1.0 - 0.45 * abs(steering))
        x += speed * math.cos(heading) * profile.dt
        y += speed * math.sin(heading) * profile.dt
        elapsed += profile.dt
        steps += 1
        after = track.project(x, y)
        errors.append(abs(after.signed_offset))
        if track.length - after.along <= profile.end_tolerance and math.hypot(end_x - x, end_y - y) <= profile.end_tolerance:
            completed = True
            break
    if errors:
        mean_abs = sum(errors) / len(errors)
        rms = math.sqrt(sum(value * value for value in errors) / len(errors))
        max_abs = max(errors)
        final_error = errors[-1]
    else:
        mean_abs = rms = max_abs = 0.0
        final_error = abs(track.project(x, y).signed_offset)
    score = _score(completed, mean_abs, rms, elapsed, lost_time, profile.max_time)
    return RunResult(completed, elapsed, mean_abs, rms, max_abs, lost_time, final_error, score, steps)
