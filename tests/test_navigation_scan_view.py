"""Laser filtering, downsampling and transform rules; no ROS or hardware."""

from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws" / "src" / "robocup_navigation"))

from robocup_navigation import scan_view


class RangeFilterTests(unittest.TestCase):
    def test_invalid_and_out_of_range_returns_are_dropped(self):
        ranges = [float('nan'), float('inf'), -1.0, 0.0, 0.1, 2.0, 100.0, 'x', None]
        points = scan_view.range_points(ranges, 0.0, 1.0, 0.2, 10.0)
        self.assertEqual([distance for _, distance in points], [2.0])

    def test_angles_come_from_the_raw_index_after_downsampling(self):
        ranges = [1.0] * 3600
        start = math.radians(180.0)
        step = -math.radians(0.1)
        points = scan_view.range_points(ranges, start, step, 0.0, 99.0)
        self.assertLessEqual(len(points), scan_view.MAX_POINTS)
        stride = math.ceil(3600 / scan_view.MAX_POINTS)
        for index, (angle, distance) in enumerate(points):
            self.assertAlmostEqual(angle, start + index * stride * step, places=9)
            self.assertEqual(distance, 1.0)

    def test_single_beam_scan_keeps_its_own_angle(self):
        points = scan_view.range_points([1.0], math.pi / 2, 0.0, 0.0, 10.0)
        self.assertEqual(len(points), 1)
        self.assertAlmostEqual(points[0][0], math.pi / 2)
        self.assertAlmostEqual(points[0][1], 1.0)

    def test_downsample_keeps_order_and_limit(self):
        points = [(float(index), 1.0) for index in range(1000)]
        chosen = scan_view.downsample(points, 720)
        self.assertLessEqual(len(chosen), 720)
        self.assertLess(len(chosen), len(points))
        self.assertEqual(chosen[0], points[0])
        self.assertEqual(chosen, sorted(chosen))
        self.assertEqual(scan_view.downsample(points, 0), [])
        self.assertEqual(scan_view.downsample([(0.0, 1.0)], 5), [(0.0, 1.0)])

    def test_non_finite_angle_metadata_yields_no_points(self):
        self.assertEqual(scan_view.range_points([1.0], float('nan'), 0.1, 0.0, 5.0), [])
        self.assertEqual(scan_view.range_points([1.0], 0.0, float('inf'), 0.0, 5.0), [])


class TransformTests(unittest.TestCase):
    def test_translation_and_rotation_offsets(self):
        # Laser mounted 0.2 m ahead and slightly right, rotated 90 degrees.
        result = scan_view.transform([(1.0, 0.0)], 0.2, -0.1, math.pi / 2)
        self.assertAlmostEqual(result[0][0], 0.2)
        self.assertAlmostEqual(result[0][1], 0.9)

    def test_identity_keeps_points(self):
        result = scan_view.transform([(1.0, 2.0), (-3.0, 4.5)])
        self.assertAlmostEqual(result[0][0], 1.0)
        self.assertAlmostEqual(result[1][1], 4.5)

    def test_non_finite_transform_is_rejected(self):
        for values in ((float('nan'), 0.0, 0.0), (0.0, float('inf'), 0.0), (0.0, 0.0, float('nan'))):
            with self.subTest(values=values), self.assertRaises(ValueError):
                scan_view.transform([(1.0, 0.0)], *values)


class CartographyTests(unittest.TestCase):
    def test_polar_to_cartesian(self):
        points = scan_view.polar_to_cartesian([(0.0, 2.0), (math.pi / 2, 3.0)])
        self.assertAlmostEqual(points[0][0], 2.0)
        self.assertAlmostEqual(points[0][1], 0.0)
        self.assertAlmostEqual(points[1][0], 0.0)
        self.assertAlmostEqual(points[1][1], 3.0)

    def test_rounded_output_is_json_safe(self):
        values = scan_view.rounded([(1.23456, -0.0004), (float('nan'), 0.0)], 3)
        self.assertEqual(values, [[1.235, -0.0]])
        self.assertEqual(scan_view.rounded([(float('inf'), 0.0)]), [])

    def test_scan_points_pipeline(self):
        points = scan_view.scan_points([1.0, float('nan'), 2.0], 0.0, math.pi / 2, 0.0, 5.0)
        self.assertEqual(len(points), 2)
        # The surviving beams keep their raw indices: 0 rad and pi rad.
        self.assertAlmostEqual(points[0][0], 1.0)
        self.assertAlmostEqual(points[1][0], -2.0)
        self.assertAlmostEqual(points[1][1], 0.0)


class StationaryTests(unittest.TestCase):
    def test_stationary_requires_finite_near_zero(self):
        self.assertTrue(scan_view.is_stationary({'x': 0.0, 'y': 0.0, 'yaw': 0.0}))
        self.assertFalse(scan_view.is_stationary({'x': 0.02, 'y': 0.0, 'yaw': 0.0}))
        self.assertFalse(scan_view.is_stationary({'x': 0.0, 'y': 0.0, 'yaw': 0.05}))
        self.assertFalse(scan_view.is_stationary(None))
        self.assertFalse(scan_view.is_stationary({'x': float('nan'), 'y': 0.0, 'yaw': 0.0}))
        self.assertFalse(scan_view.is_stationary({'x': 0.0}))


if __name__ == '__main__':
    unittest.main()
