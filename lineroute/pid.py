"""PID controller used by both the simulator and autotuner."""
from __future__ import annotations

import math


class PIDController:
    """PID with derivative on error and clamped integral contribution."""

    def __init__(self, kp, ki=0.0, kd=0.0, integral_limit=1.0, output_limit=1.0):
        for name, value in (("kp", kp), ("ki", ki), ("kd", kd)):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        if not math.isfinite(integral_limit) or integral_limit <= 0.0:
            raise ValueError("integral_limit must be finite and positive")
        if not math.isfinite(output_limit) or output_limit <= 0.0:
            raise ValueError("output_limit must be finite and positive")
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = float(integral_limit)
        self.output_limit = float(output_limit)
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error, dt):
        error = float(error)
        dt = float(dt)
        if not math.isfinite(error) or not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("error must be finite and dt must be positive")
        self.integral += error * dt
        if self.ki > 0.0:
            limit = self.integral_limit / self.ki
            self.integral = max(-limit, min(limit, self.integral))
        else:
            self.integral = 0.0
        derivative = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-self.output_limit, min(self.output_limit, output))
