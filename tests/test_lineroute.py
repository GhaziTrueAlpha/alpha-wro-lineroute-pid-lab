import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from lineroute.pid import PIDController
from lineroute.simulation import Profile, RunResult, run
from lineroute.track import Projection, Track
from lineroute.tuner import DEFAULT_SEEDS, TuneResult, evaluate_gains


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
            Profile(start_offset=0.6)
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


if __name__ == "__main__":
    unittest.main()
