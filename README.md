# LineRoute PID Autotune Lab

WRO RoboMission teams burn practice runs guessing line-follower gains and only discover corner cutting or gap panic on the mat. LineRoute PID Autotune Lab simulates a differential robot on a polyline route with sensor noise and line gaps, searches PID gains across multiple deterministic noise seeds, and prints a Pybricks GAINS block for the real robot.

**Stack:** WRO - RoboMission  
**Edition:** Public  
**Maintainer:** Alpha Insiders

## Features
- Polyline track model with arc-length projection, signed cross-track error and configurable line-gap zones
- PID controller with derivative low-pass, integral anti-windup and safe coasting when the line is lost
- Multi-seed coarse-to-fine autotuner using robust score plus worst-run penalty and cached candidate evaluation
- JSON/text CLI, Pybricks SPIKE Prime three-sensor driver and stdlib unittest suite

## Quick start
```bash
Run python sim.py to autotune the default practice route and print a Pybricks GAINS block, or python sim.py --gains 3.0,0.1,0.2 --seeds 3 for fixed-gain evaluation; add --json for machine-readable output. Run tests with python -m unittest discover -s tests -v. Paste the GAINS block into robot/pybricks_line_follower.py for Port.A/B drive motors and Port.C/D/E color sensors.
```

## Project layout
- `CHANGELOG.md`
- `LICENSE`
- `README.md`
- `VERSION`
- `docs/DEVLOG.md`
- `lineroute/__init__.py`
- `lineroute/pid.py`
- `lineroute/simulation.py`
- `lineroute/track.py`
- `lineroute/tuner.py`
- `robot/pybricks_line_follower.py`
- `sim.py`
- `tests/test_lineroute.py`

## Versioning
This repository follows a versioned commit timeline: each commit in the history records a concrete milestone, starting from 0.1.0 up to v1.0.0. See `CHANGELOG.md` for the full release timeline.

## License
MIT © 2026 Alpha Insiders
