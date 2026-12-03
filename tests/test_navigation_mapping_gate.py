"""Regression tests for sparse SLAM scans and translation-only front-end gating."""
from pathlib import Path
import sys,unittest,math,yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'robot_ws/src/robocup_navigation'))
from robocup_navigation.mapping_gate import MotionScanGate, MappingCorrection
from robocup_navigation.depth_filter import rotation_matrix
import numpy as np
from robocup_navigation.teleop_policy import manual_speed_profile

class MappingGateTests(unittest.TestCase):
    def boot(self,gate=None,yaw=0.):
        gate=gate or MotionScanGate()
        for i in range(5):self.assertTrue(gate.accept(100+i*.21,0.,0.,yaw))
        return gate
    def test_pure_rotation_without_translation_is_forwarded(self):
        g=self.boot();self.assertTrue(g.accept(101.1,0.,0.,.081))
        self.assertFalse(g.accept(101.2,0.,0.,.20))
        self.assertTrue(g.accept(101.4,0.,0.,.20))
    def test_translation_and_stationary_refresh_have_independent_triggers(self):
        g=self.boot();self.assertFalse(g.accept(101.1,.03,0.,0.))
        self.assertTrue(g.accept(101.2,.121,0.,0.))
        self.assertFalse(g.accept(102.,.121,0.,0.))
        self.assertTrue(g.accept(103.21,.121,0.,0.))
    def test_wraparound_does_not_invent_a_full_rotation(self):
        g=self.boot(yaw=3.12);self.assertFalse(g.accept(101.1,0.,0.,-3.12))
        self.assertTrue(g.accept(101.2,0.,0.,-3.0))
    def test_invalid_or_nonincreasing_stamps_do_not_replace_anchor(self):
        g=self.boot();last=g.last
        for t,x in [(0,0.),(100,0.),(101.1,float('nan'))]:self.assertFalse(g.accept(t,x,0.,0.))
        self.assertEqual(g.last,last)
    def test_invalid_configuration_rejected(self):
        for kw in [{'distance':0},{'heading':float('nan')},{'period':-1},{'refresh':.1}]:
            with self.assertRaises(ValueError):MotionScanGate(**kw)
    def test_stationary_scans_are_bounded(self):
        g=MotionScanGate()
        for i in range(601):g.accept(100+i*.1,0.,0.,0.)
        self.assertGreaterEqual(g.forwarded,30);self.assertLessEqual(g.forwarded,35)
    def test_mapping_profile_wires_the_gate_and_disables_inner_translation_filter(self):
        from robocup_navigation.processes import package_root
        root=package_root()
        p=yaml.safe_load((root/'config/mapping_competition.yaml').read_text())['slam_toolbox']['ros__parameters']
        self.assertEqual(p['scan_topic'],'/robocup/mapping_scan');self.assertEqual(p['minimum_travel_distance'],0.)
        self.assertLess(p['minimum_time_interval'],MotionScanGate().period);self.assertEqual(p['map_update_interval'],1.)
        launch=(root/'launch/mapping.launch.py').read_text();self.assertIn("executable='mapping_scan_gate'",launch)
        self.assertIn('target_action=gate',launch);self.assertIn('target_action=slam',launch)
        self.assertEqual(p['transform_publish_period'], 0.0)
        self.assertIn("parameters=[clock]", launch)
        self.assertIn("clock, {'transform_publish_period':0.0}", launch)
    def test_mapping_speed_caps_match_reported_limits_without_affecting_other_modes(self):
        h={'connected':True,'guard_ready':True,'guard_age':.01,'guard':{'mode_limits':{'manual':{'x':.4,'y':.1,'yaw':.8}}}}
        normal=manual_speed_profile(h);mapping=manual_speed_profile(h,mapping=True)
        self.assertEqual(normal['limits']['yaw'],.8);self.assertEqual(mapping['limits'],{'x':.25,'y':.1,'yaw':.35})
        self.assertEqual(mapping['defaults']['angular'],.3)

class MappingCorrectionTests(unittest.TestCase):
    identity = (0., 0., 0., 1.)
    origin = (0., 0., 0.)

    def test_matches_exact_sent_scan_and_composes_full_odometry(self):
        correction = MappingCorrection(5.)
        odom_translation = (1.9, -2.7, 0.11)
        odom_rotation = np.array((.13, -.21, .72, .61))
        map_translation = (-4.6, 7.5, 0.)
        map_rotation = (0., 0., math.sin(-3.12 / 2), math.cos(-3.12 / 2))
        correction.remember_scan(1_000_000_001, odom_translation, odom_rotation)
        self.assertFalse(correction.update(1_000_000_002, 1_100_000_000, map_translation, map_rotation))
        self.assertTrue(correction.update(1_000_000_001, 1_100_000_000, map_translation, map_rotation))
        position, rotation = correction.current(2_000_000_000)
        np.testing.assert_allclose(position + rotation_matrix(rotation) @ odom_translation, map_translation, atol=1e-12)
        np.testing.assert_allclose(rotation_matrix(rotation) @ rotation_matrix(odom_rotation), rotation_matrix(map_rotation), atol=1e-12)

    def test_missing_expired_or_future_measurements_do_not_publish(self):
        correction = MappingCorrection(5.)
        self.assertIsNone(correction.current(1))
        for source_ns, now_ns in [(1, 5_000_000_002), (100, 99)]:
            correction.remember_scan(source_ns, self.origin, self.identity)
            self.assertFalse(correction.update(source_ns, now_ns, self.origin, self.identity))
            self.assertIsNone(correction.current(now_ns))
        correction.remember_scan(1_000_000_000, self.origin, self.identity)
        self.assertTrue(correction.update(1_000_000_000, 2_800_000_000, self.origin, self.identity))
        self.assertIsNotNone(correction.current(6_000_000_000))
        # The 5 s deadline starts at the measurement, not when SLAM replied.
        self.assertIsNone(correction.current(6_000_000_001))
        self.assertIsNone(correction.current(999_999_999))

    def test_old_duplicate_invalid_poses_cannot_replace_newer_correction(self):
        correction = MappingCorrection(5.)
        for ns in [100, 200, 300, 400]:
            correction.remember_scan(ns, self.origin, self.identity)
        self.assertTrue(correction.update(200, 250, self.origin, self.identity))
        for ns, pos, quat in [(100, self.origin, self.identity), (200, self.origin, self.identity),
                              (300, (0., float('nan'), 0.), self.identity), (400, self.origin, (0., 0., 0., 0.))]:
            self.assertFalse(correction.update(ns, 500, pos, quat))
        self.assertEqual(correction.stamp_ns, 200)
        self.assertEqual(correction.current(500), (self.origin, self.identity))

    def test_dropped_or_unaccepted_scans_have_bounded_memory(self):
        correction = MappingCorrection(5.)
        for ns in range(1, 300):
            correction.remember_scan(ns, self.origin, self.identity)
        self.assertLessEqual(len(correction.sent_odometry), 128)
        self.assertFalse(correction.update(1, 300, self.origin, self.identity))
        self.assertTrue(correction.update(299, 300, self.origin, self.identity))
