"""Laser display state and TF-at-scan-time rules; no ROS, DDS or hardware."""

from pathlib import Path
import math
import sys
import time
import unittest
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws" / "src" / "robocup_navigation"))

from robocup_navigation.ros_backend import RosBackend, _BackendNode


def stamped(x, y, yaw=0.0):
    return SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=x, y=y),
        rotation=SimpleNamespace(x=0.0, y=0.0,
                                 z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))))


class FakeBuffer:
    def __init__(self, transforms=None, failing=()):
        self.transforms = dict(transforms or {})
        self.failing = set(failing)
        self.calls = []

    def lookup_transform(self, target, source, moment, timeout=None):
        self.calls.append((target, source, getattr(moment, 'nanoseconds', moment)))
        if target in self.failing:
            raise RuntimeError('TF for ' + target + ' unavailable')
        return self.transforms[target]


class FakeNode:
    def __init__(self, buffer):
        self.tf_buffer = buffer
        self.navigator = SimpleNamespace(server_is_ready=lambda: True)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=time.time_ns()))


def feed(backend, stamp_ns, ranges, frame='laser', angle_min=0.0, increment=0.0,
         range_min=0.0, range_max=100.0):
    message = SimpleNamespace(
        header=SimpleNamespace(frame_id=frame,
                               stamp=SimpleNamespace(sec=stamp_ns // 1_000_000_000,
                                                     nanosec=stamp_ns % 1_000_000_000)),
        ranges=list(ranges), angle_min=angle_min, angle_increment=increment,
        range_min=range_min, range_max=range_max)
    _BackendNode.on_scan(SimpleNamespace(backend=backend), message)


class ScanBackendTests(unittest.TestCase):
    def make(self, buffer):
        backend = RosBackend('.')
        backend._started = True
        backend._node = FakeNode(buffer)
        backend._thread = SimpleNamespace(is_alive=lambda: True)
        backend._map_key = 'map-a'
        return backend

    def test_map_and_base_points_use_the_scan_time_transform(self):
        buffer = FakeBuffer({'map': stamped(10.0, 20.0, math.pi / 2),
                             'base_footprint': stamped(0.2, 0.0, 0.0)})
        backend = self.make(buffer)
        stamp = time.time_ns()
        feed(backend, stamp, [1.0])
        result = backend.scan_snapshot(map_id='map-a', mode='navigation', epoch='e1')
        self.assertTrue(result['map_tf_ok'])
        self.assertTrue(result['base_tf_ok'])
        self.assertAlmostEqual(result['map_points'][0][0], 10.0, places=3)
        self.assertAlmostEqual(result['map_points'][0][1], 21.0, places=3)
        self.assertAlmostEqual(result['base_points'][0][0], 1.2, places=3)
        self.assertAlmostEqual(result['base_points'][0][1], 0.0, places=3)
        # Both lookups must use the scan stamp, never "latest".
        self.assertEqual([call[2] for call in buffer.calls], [stamp, stamp])
        self.assertEqual(result['epoch'], 'e1')
        self.assertEqual(result['map_id'], 'map-a')
        self.assertEqual(result['mode'], 'navigation')
        self.assertEqual(result['scan_frame'], 'laser')

    def test_zero_stamp_is_refused(self):
        backend = self.make(FakeBuffer({'map': stamped(0, 0), 'base_footprint': stamped(0, 0)}))
        feed(backend, 0, [1.0])
        result = backend.scan_snapshot()
        self.assertIn('时间戳', result['reason'])
        self.assertEqual(result['map_points'], [])
        self.assertEqual(result['base_points'], [])

    def test_stale_scan_is_reported_and_not_drawn(self):
        backend = self.make(FakeBuffer({'map': stamped(0, 0), 'base_footprint': stamped(0, 0)}))
        feed(backend, time.time_ns() - 5_000_000_000, [1.0])
        result = backend.scan_snapshot()
        self.assertIn('过期', result['reason'])
        self.assertEqual(result['map_points'], [])
        self.assertEqual(result['base_points'], [])

    def test_missing_map_tf_still_allows_the_draft_preview(self):
        buffer = FakeBuffer({'base_footprint': stamped(0.0, 0.0)}, failing={'map'})
        backend = self.make(buffer)
        feed(backend, time.time_ns(), [2.0])
        result = backend.scan_snapshot()
        self.assertFalse(result['map_tf_ok'])
        self.assertTrue(result['base_tf_ok'])
        self.assertEqual(result['map_points'], [])
        self.assertEqual(len(result['base_points']), 1)
        self.assertIn('仅能预览初始位姿', result['reason'])

    def test_missing_both_transforms_is_explained(self):
        backend = self.make(FakeBuffer(failing={'map', 'base_footprint'}))
        feed(backend, time.time_ns(), [2.0])
        result = backend.scan_snapshot()
        self.assertFalse(result['map_tf_ok'])
        self.assertFalse(result['base_tf_ok'])
        self.assertIn('无法按扫描时间查询', result['reason'])

    def test_empty_frame_and_missing_scan_are_explained(self):
        backend = self.make(FakeBuffer())
        self.assertIn('尚未收到激光数据', backend.scan_snapshot()['reason'])
        feed(backend, time.time_ns(), [1.0], frame='')
        self.assertIn('坐标系', backend.scan_snapshot()['reason'])

    def test_downsampled_scan_is_bounded(self):
        backend = self.make(FakeBuffer({'map': stamped(0, 0), 'base_footprint': stamped(0, 0)}))
        feed(backend, time.time_ns(), [1.0] * 3600, increment=math.radians(0.1))
        result = backend.scan_snapshot()
        self.assertLessEqual(len(result['map_points']), 720)
        self.assertGreater(len(result['map_points']), 0)

    def test_stationary_flag_follows_fresh_odometry(self):
        backend = self.make(FakeBuffer({'map': stamped(0, 0), 'base_footprint': stamped(0, 0)}))
        feed(backend, time.time_ns(), [1.0])
        backend._odom_velocity = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        backend._odom_received = time.monotonic()
        self.assertTrue(backend.scan_snapshot()['stationary'])
        backend._odom_velocity = {'x': 0.2, 'y': 0.0, 'yaw': 0.0}
        self.assertFalse(backend.scan_snapshot()['stationary'])
        backend._odom_received = time.monotonic() - 5.0
        self.assertFalse(backend.scan_snapshot()['stationary'])

    def test_reading_the_scan_never_changes_control_state(self):
        backend = self.make(FakeBuffer({'map': stamped(0, 0), 'base_footprint': stamped(0, 0)}))
        feed(backend, time.time_ns(), [1.0])
        before = backend.snapshot()
        backend.scan_snapshot()
        after = backend.snapshot()
        self.assertEqual(before['control_mode'], 'idle')
        self.assertEqual(after['control_mode'], 'idle')
        self.assertFalse(after['active_goal'])
        self.assertFalse(after['localization_ready'])

    def test_scan_is_absent_before_start(self):
        backend = RosBackend('.')
        self.assertIn('未运行', backend.scan_snapshot()['reason'])


if __name__ == '__main__':
    unittest.main()
