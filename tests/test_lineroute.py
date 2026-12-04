import io
import json
import math
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import sim
from lineroute.pid import PIDController
from lineroute.simulation import Profile, RunResult, run
from lineroute.track import Projection, Track
from lineroute.tuner import DEFAULT_SEEDS, TuneResult, evaluate_gains, tune


class TrackTests(unittest.TestCase):
    def test_default_route_geometry(self):
        route = Track.default_route()
        self.assertAlmostEqual(route.length, 8.4336, places=3)
        self.assertEqual(len(route.points), 11)
        self.assertEqual(len(route.gaps), 2)
        self.assertEqual(route.points[0], (0.0, 0.0))
        self.assertEqual(route.points[-1], (0.15, 1.5))

    def test_projection_gaps_and_samples(self):
        route = Track.default_route()
        left = route.project(1.0, 0.2)
        self.assertIsInstance(left, Projection)
        self.assertAlmostEqual(left.along, 1.0, places=6)
        self.assertAlmostEqual(left.signed_offset, 0.2, places=6)
        self.assertEqual(left.segment, 0)
        right = route.project(1.0, -0.2)
        self.assertAlmostEqual(right.signed_offset, -0.2, places=6)
        self.assertTrue(route.in_gap(2.5))
        self.assertFalse(route.in_gap(2.0))
        self.assertTrue(route.in_gap(5.7))
        x, y, heading, tx, ty = route.point_at(0.0)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(heading, 0.0)
        self.assertAlmostEqual(tx, 1.0)
        self.assertAlmostEqual(ty, 0.0)
        end = route.point_at(999.0)
        self.assertAlmostEqual(end[0], 0.15)
        self.assertAlmostEqual(end[1], 1.5)

    def test_duplicate_removal_and_gap_normalization(self):
        track = Track([(0.0, 0.0), (0.0, 0.0), (2.0, 0.0), (2.0, 0.0)], gaps=[(1.8, 0.5), (-3.0, 0.1)])
        self.assertEqual(track.points, ((0.0, 0.0), (2.0, 0.0)))
        self.assertEqual(track.length, 2.0)
        self.assertEqual(len(track.gaps), 2)
        self.assertEqual(track.gaps[0], (0.5, 1.8))
        self.assertEqual(track.gaps[1], (0.0, 0.1))

    def test_invalid_track_inputs(self):
        with self.assertRaises(ValueError):
            Track([(0.0, 0.0)])
        with self.assertRaises(ValueError):
            Track([(0.0, 0.0), (0.0, 0.0)])
        with self.assertRaises(ValueError):
            Track([(0.0, 0.0), (float("nan"), 1.0)])
        with self.assertRaises(ValueError):
            Track([(0.0, 0.0), (1.0, 0.0)], gaps=[(0.5,)])
        route = Track.default_route()
        with self.assertRaises(ValueError):
            route.project(float("inf"), 0.0)
        with self.assertRaises(ValueError):
            route.point_at(float("nan"))
        with self.assertRaises(ValueError):
            route.in_gap(float("nan"))


class PIDTests(unittest.TestCase):
    def test_proportional_integral_output_and_clamp(self):
        pid = PIDController(2.0, 1.0, 0.5, derivative_tau=0.0, integral_limit=1.0, output_limit=2.0)
        self.assertAlmostEqual(pid.update(0.3, 0.1), 0.63, places=9)
        self.assertAlmostEqual(pid.integral, 0.03, places=9)
        self.assertEqual(pid.derivative, 0.0)
        self.assertAlmostEqual(pid.update(0.3, 0.1), 0.66, places=9)
        for _ in range(100):
            value = pid.update(10.0, 0.1)
        self.assertAlmostEqual(value, 2.0, places=9)
        self.assertLessEqual(pid.integral, 1.0 + 1e-9)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)
        self.assertIsNone(pid.prev_error)

    def test_derivative_filter_and_coast(self):
        filtered = PIDController(0.0, 0.0, 1.0, derivative_tau=0.1)
        self.assertEqual(filtered.update(1.0, 0.01), 0.0)
        value = filtered.update(1.01, 0.01)
        self.assertGreater(value, 0.05)
        self.assertLess(value, 0.2)
        raw = PIDController(0.0, 0.0, 1.0, derivative_tau=0.0, output_limit=200.0)
        self.assertEqual(raw.update(0.0, 0.01), 0.0)
        self.assertAlmostEqual(raw.update(1.0, 0.01), 100.0, delta=1e-9)
        self.assertAlmostEqual(raw.update(1.0, 0.01), 0.0, delta=1e-9)

        coast_pid = PIDController(0.0, 1.0, 0.0, derivative_tau=0.0)
        coast_pid.update(1.0, 0.1)
        coast_pid.update(1.0, 0.1)
        self.assertAlmostEqual(coast_pid.integral, 0.2, places=9)
        self.assertEqual(coast_pid.coast(0.1), 0.0)
        self.assertAlmostEqual(coast_pid.integral, 0.1, places=9)
        self.assertIsNone(coast_pid.prev_error)
        self.assertAlmostEqual(coast_pid.update(0.0, 0.1), 0.1, places=9)

    def test_validation(self):
        with self.assertRaises(ValueError):
            PIDController(-1.0)
        with self.assertRaises(ValueError):
            PIDController(1.0, derivative_tau=-0.1)
        with self.assertRaises(ValueError):
            PIDController(1.0, integral_limit=0.0)
        pid = PIDController(1.0)
        with self.assertRaises(ValueError):
            pid.update(float("nan"), 0.02)
        with self.assertRaises(ValueError):
            pid.update(0.1, 0.0)
        with self.assertRaises(ValueError):
            pid.coast(-0.1)


class SimulationTests(unittest.TestCase):
    def test_straight_line_converges(self):
        track = Track([(0.0, 0.0), (2.5, 0.0)])
        result = run(track, PIDController(2.5, 0.2, 0.1), Profile(seed=3, noise=0.0, start_offset=0.05, max_time=25.0))
        self.assertIsInstance(result, RunResult)
        self.assertTrue(result.completed)
        self.assertLess(result.mean_abs_error, 0.05)
        self.assertLess(result.max_abs_error, 0.1)
        self.assertEqual(result.lost_time, 0.0)
        self.assertEqual(result.steps, 231)
        self.assertGreater(result.score, 0.0)
        payload = result.to_dict()
        self.assertIn("mean_abs_error", payload)
        self.assertEqual(payload["steps"], 231)

    def test_gap_coasting_records_lost_time(self):
        track = Track([(0.0, 0.0), (2.0, 0.0)], gaps=[(0.8, 1.2)])
        result = run(track, PIDController(2.5, 0.2, 0.1), Profile(seed=3, noise=0.0, max_time=20.0))
        self.assertTrue(result.completed)
        self.assertGreater(result.lost_time, 0.6)
        self.assertLess(result.lost_time, 0.9)
        self.assertLess(result.max_abs_error, 1e-9)
        self.assertAlmostEqual(result.score, 0.02 * result.time + 0.05 * result.lost_time, places=9)

    def test_incomplete_run_scores_penalty(self):
        track = Track([(0.0, 0.0), (4.0, 0.0)])
        result = run(track, PIDController(2.0, 0.0, 0.0), Profile(seed=1, noise=0.0, max_time=0.5))
        self.assertFalse(result.completed)
        self.assertGreater(result.score, 1000.0)
        self.assertGreater(result.steps, 0)

    def test_profile_and_type_validation(self):
        with self.assertRaises(ValueError):
            Profile(speed=0.0)
        with self.assertRaises(ValueError):
            Profile(noise=-0.1)
        with self.assertRaises(ValueError):
            Profile(dt=0.5)
        with self.assertRaises(ValueError):
            Profile(seed=1.5)
        with self.assertRaises(ValueError):
            Profile(seed="7")
        with self.assertRaises(ValueError):
            Profile(start_offset=0.6)
        with self.assertRaises(ValueError):
            Profile(start_heading=4.0)
        with self.assertRaises(TypeError):
            run("not-a-track", PIDController(1.0))
        with self.assertRaises(TypeError):
            run(Track([(0.0, 0.0), (1.0, 0.0)]), "not-a-pid")
        self.assertEqual(Profile(seed=7).with_seed(19).seed, 19)


class TunerTests(unittest.TestCase):
    def test_fixed_gains_on_default_route(self):
        result = evaluate_gains(Track.default_route(), 3.0, 0.1, 0.2, seeds=DEFAULT_SEEDS, start_offset=0.06)
        self.assertIsInstance(result, TuneResult)
        self.assertTrue(result.completed)
        self.assertEqual(len(result.runs), 3)
        self.assertEqual(result.seeds, DEFAULT_SEEDS)
        self.assertLess(result.mean_abs_error, 0.08)
        self.assertLess(result.max_abs_error, 0.25)
        self.assertLess(result.score, 1.0)
        self.assertTrue(all(item.lost_time > 0.5 for item in result.runs))
        self.assertAlmostEqual(result.average_time, sum(item.time for item in result.runs) / 3.0, places=9)
        self.assertIn("GAINS = {", result.config_snippet())
        self.assertEqual(result.to_dict()["kp"], 3.0)

    def test_tune_returns_complete_robust_gains(self):
        result = tune(Track.default_route(), seeds=(7, 19), start_offset=0.06)
        self.assertTrue(result.completed)
        self.assertEqual(len(result.runs), 2)
        self.assertEqual(result.seeds, (7, 19))
        self.assertGreaterEqual(result.kp, 1.0)
        self.assertLessEqual(result.kp, 4.0)
        self.assertGreaterEqual(result.ki, 0.0)
        self.assertGreaterEqual(result.kd, 0.0)
        self.assertLess(result.mean_abs_error, 0.08)
        self.assertLess(result.score, 1.0)
        self.assertIn('"kp": %.3f' % result.kp, result.config_snippet())
        self.assertAlmostEqual(result.worst_time, max(item.time for item in result.runs), places=9)

    def test_seed_and_gain_validation(self):
        track = Track.default_route()
        with self.assertRaises(ValueError):
            evaluate_gains(track, -1.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            evaluate_gains(track, float("nan"), 0.0, 0.0)
        with self.assertRaises(ValueError):
            evaluate_gains(track, 3.0, 0.0, 0.0, seeds=())
        with self.assertRaises(ValueError):
            evaluate_gains(track, 3.0, 0.0, 0.0, seeds=(7, 7))
        with self.assertRaises(ValueError):
            evaluate_gains(track, 3.0, 0.0, 0.0, seeds=(7, 19, 31, 43, 55, 67))
        with self.assertRaises(ValueError):
            evaluate_gains(track, 3.0, 0.0, 0.0, seeds=("bad",))
        with self.assertRaises(ValueError):
            evaluate_gains(track, 3.0, 0.0, 0.0, start_offset=0.6)
        with self.assertRaises(TypeError):
            evaluate_gains("not-a-track", 3.0, 0.0, 0.0)
        with self.assertRaises(TypeError):
            evaluate_gains(track, 3.0, 0.0, 0.0, profile="fast")
        with self.assertRaises(TypeError):
            tune(None)
        with self.assertRaises(ValueError):
            tune(track, seeds=())


class CliTests(unittest.TestCase):
    def test_fixed_gain_json_cli(self):
        buffer = io.StringIO()
        with redirect_stdout(buffer):
            code = sim.main(["--gains", "3.0,0.1,0.2", "--seeds", "2", "--start-offset", "0.06", "--json"])
        self.assertEqual(code, 0)
        payload = json.loads(buffer.getvalue())
        self.assertTrue(payload["completed"])
        self.assertEqual(payload["seeds"], [7, 19])
        self.assertEqual(len(payload["runs"]), 2)
        self.assertAlmostEqual(payload["kp"], 3.0)
        self.assertIn("GAINS = {", payload["config_snippet"])
        self.assertGreater(payload["runs"][0]["steps"], 500)
        self.assertGreater(payload["runs"][0]["lost_time"], 0.5)

    def test_text_report_cli(self):
        buffer = io.StringIO()
        with redirect_stdout(buffer):
            code = sim.main(["--gains", "3.0,0.1,0.2", "--seeds", "1"])
        self.assertEqual(code, 0)
        text = buffer.getvalue()
        self.assertIn("Fixed gains: Kp=3.000 Ki=0.100 Kd=0.200", text)
        self.assertIn("Route: 8.43 m | 2 line gaps", text)
        self.assertIn("Pybricks config snippet", text)

    def test_parse_helpers(self):
        self.assertEqual(sim.make_seeds(3), (7, 19, 31))
        self.assertEqual(sim.parse_gains("3, 0.1, 0.2"), (3.0, 0.1, 0.2))
        for bad in ("3,0.1", "3,oops,0.2", "-1,0.1,0.2", "nan,0.1,0.2", "3,,0.2"):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    sim.parse_gains(bad)
        for count in (0, 6):
            with self.assertRaises(ValueError):
                sim.make_seeds(count)

    def test_bad_cli_input_exits_two(self):
        for argv in (["--seeds", "9"], ["--seeds", "0"], ["--gains", "3.0,oops,0.2"], ["--gains", "3.0,0.1"], ["--start-offset", "0.8"]):
            with self.subTest(argv=argv):
                error_buffer = io.StringIO()
                with redirect_stderr(error_buffer), self.assertRaises(SystemExit) as ctx:
                    sim.main(argv)
                self.assertEqual(ctx.exception.code, 2)
                self.assertTrue(error_buffer.getvalue())


if __name__ == "__main__":
    unittest.main()
