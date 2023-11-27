"""PID controller used by both the simulator and autotuner."""
from __future__ import annotations

import math


class PIDController:
    """PID with filtered derivative, bounded integral term and lost-line coasting."""

    def __init__(self, kp, ki=0.0, kd=0.0, derivative_tau=0.04, integral_limit=1.0, output_limit=1.0):
        for name, value in (("kp", kp), ("ki", ki), ("kd", kd)):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        if not math.isfinite(derivative_tau) or derivative_tau < 0.0:
            raise ValueError("derivative_tau must be finite and non-negative")
        if not math.isfinite(integral_limit) or integral_limit <= 0.0:
            raise ValueError("integral_limit must be finite and positive")
        if not math.isfinite(output_limit) or output_limit <= 0.0:
            raise ValueError("output_limit must be finite and positive")
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.derivative_tau = float(derivative_tau)
        self.integral_limit = float(integral_limit)
        self.output_limit = float(output_limit)
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = None
        self.derivative = 0.0

    def update(self, error, dt):
        error = float(error)
        dt = float(dt)
        if not math.isfinite(error) or not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("error must be finite and dt must be positive")
        if self.ki > 0.0:
            self.integral += error * dt
            limit = self.integral_limit / self.ki
            self.integral = max(-limit, min(limit, self.integral))
        raw_derivative = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        alpha = 1.0 if self.derivative_tau <= 0.0 else dt / (self.derivative_tau + dt)
        self.derivative += alpha * (raw_derivative - self.derivative)
        self.prev_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * self.derivative
        return max(-self.output_limit, min(self.output_limit, output))

    def coast(self, dt):
        """Return zero steering while a line gap is crossed and bleed stored integral."""
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        self.integral *= max(0.0, 1.0 - dt / 0.2)
        self.prev_error = None
        self.derivative = 0.0
        return 0.0
