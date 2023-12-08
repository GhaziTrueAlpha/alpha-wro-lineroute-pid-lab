# LineRoute PID Autotune Lab

> WRO RoboMission teams burn practice runs guessing line-follower gains and only discover corner cutting or gap panic on the mat. LineRoute PID Autotune Lab simulates a differential robot on a polyline route with sensor noise and line gaps, searches PID gains across multiple deterministic noise seeds, and prints a Pybricks GAINS block for the real robot.

**Stack:** WRO - RoboMission

**Status:** v0.9.0 development checkpoint (2023-12-08)

## Recent checkpoints
- v0.4.0 (2021-10-01): document Implement basic PID controller with output and integral clamps implementation notes in DEVLOG
- v0.5.0 (2021-10-12): review Implement basic PID controller with output and integral clamps implementation notes in DEVLOG
- v0.6.0 (2022-04-20): Implement basic PID controller with output and integral clamps
- v0.7.0 (2022-04-24): outline Add derivative low-pass, integral decay and coast helper for lost lines implementation notes in DEVLOG
- v0.8.0 (2023-11-27): Add derivative low-pass, integral decay and coast helper for lost lines
- v0.9.0 (2023-12-08): expand Simulate noisy line following with deterministic seeds and scoring implementation notes in DEVLOG

## Next milestone
- v0.10.0: Simulate noisy line following with deterministic seeds and scoring
