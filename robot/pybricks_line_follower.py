"""Pybricks line-following driver for a 3-sensor array on SPIKE Prime / Inventor Hub.

Paste the GAINS block printed by sim.py after autotuning, then run on the hub.
Ports: A = left motor, B = right motor, C = left sensor, D = centre sensor, E = right sensor.
"""
from pybricks.hubs import PrimeHub
from pybricks.pupdevices import ColorSensor, Motor
from pybricks.parameters import Direction, Port
from pybricks.robotics import DriveBase
from pybricks.tools import StopWatch, wait

GAINS = {"kp": 3.350, "ki": 0.500, "kd": 0.375}
DRIVE_SPEED = 220          # mm/s at full pace
TURN_RATE_SCALE = 120      # deg/s at steering command 1.0
ERROR_SCALE = 0.06         # metres of equivalent lateral error for full sensor deflection
LOST_DARKNESS = 18         # total darkness below this means the line array sees only white
DERIVATIVE_TAU = 0.04
INTEGRAL_LIMIT = 1.0


class LinePID:
    """Mirror of lineroute.pid.PIDController tuned for the robot loop."""

    def __init__(self, kp, ki, kd, tau=DERIVATIVE_TAU, integral_limit=INTEGRAL_LIMIT, output_limit=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.tau, self.integral_limit, self.output_limit = tau, integral_limit, output_limit
        self.integral = 0.0
        self.prev_error = None
        self.derivative = 0.0

    def update(self, error, dt):
        if self.ki > 0.0:
            self.integral += error * dt
            limit = self.integral_limit / self.ki
            self.integral = max(-limit, min(limit, self.integral))
        raw = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        alpha = 1.0 if self.tau <= 0.0 else dt / (self.tau + dt)
        self.derivative += alpha * (raw - self.derivative)
        self.prev_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * self.derivative
        return max(-self.output_limit, min(self.output_limit, output))

    def coast(self, dt):
        self.integral *= max(0.0, 1.0 - dt / 0.2)
        self.prev_error = None
        self.derivative = 0.0
        return 0.0


def main():
    PrimeHub()
    left = Motor(Port.A, Direction.COUNTERCLOCKWISE)
    right = Motor(Port.B, Direction.CLOCKWISE)
    drive = DriveBase(left, right, wheel_diameter=62.4, axle_track=112.0)
    sensors = (ColorSensor(Port.C), ColorSensor(Port.D), ColorSensor(Port.E))
    pid = LinePID(GAINS["kp"], GAINS["ki"], GAINS["kd"])
    watch = StopWatch()
    last_ms = watch.time()
    while True:
        now = watch.time()
        dt = max(0.01, min(0.1, (now - last_ms) / 1000.0))
        last_ms = now
        darkness = [max(0, 100 - sensor.reflection()) for sensor in sensors]
        total = sum(darkness)
        if total < LOST_DARKNESS:
            command = pid.coast(dt)
        else:
            # Right sensor weighted positive: line to the right gives positive error and positive turn.
            error = (darkness[2] - darkness[0]) / total * ERROR_SCALE
            command = pid.update(error, dt)
        drive.drive(DRIVE_SPEED, command * TURN_RATE_SCALE)
        wait(10)


if __name__ == "__main__":
    main()
