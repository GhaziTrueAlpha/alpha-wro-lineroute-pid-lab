# LineRoute PID Autotune Lab

> WRO RoboMission teams burn practice runs guessing line-follower gains and only discover corner cutting or gap panic on the mat. LineRoute PID Autotune Lab simulates a differential robot on a polyline route with sensor noise and line gaps, searches PID gains across multiple deterministic noise seeds, and prints a Pybricks GAINS block for the real robot.

**Stack:** WRO - RoboMission

**Status:** v0.14.0 development checkpoint (2026-06-24)

## Recent checkpoints
- v0.9.0 (2023-12-08): expand Simulate noisy line following with deterministic seeds and scoring implementation notes in DEVLOG
- v0.10.0 (2025-09-01): Simulate noisy line following with deterministic seeds and scoring
- v0.11.0 (2026-02-14): Coast across line gaps and record lost-line time in simulation score
- v0.12.0 (2026-02-16): capture Add seeded gain evaluator and coarse PID grid search implementation notes in DEVLOG
- v0.13.0 (2026-06-21): Add seeded gain evaluator and coarse PID grid search
- v0.14.0 (2026-06-24): document Refine best gains locally with caching and validated seed handling implementation notes in DEVLOG

## Next milestone
- v0.15.0: Refine best gains locally with caching and validated seed handling
