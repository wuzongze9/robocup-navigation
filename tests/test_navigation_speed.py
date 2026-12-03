"""Offline speed policy, API and guard-output regressions; no ROS publishers."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import sys,tempfile,threading,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'robot_ws/src/robocup_navigation'))
from robocup_navigation.teleop_policy import manual_speed_profile,guard_mode_limits
from robocup_navigation.server import ConsoleApp,RequestError
from robocup_navigation.guard import VelocityGuard
import robocup_navigation.guard as guard_module


def health(manual=None):
    return {'connected':True,'guard_ready':True,'guard_age':.01,'guard':{'mode_limits':{'manual':manual or {'x':.4,'y':.1,'yaw':.8}}}}


class ManualSpeedPolicyTests(unittest.TestCase):
    def test_current_caps_are_bounded_by_project_hard_limits(self):
        self.assertEqual(manual_speed_profile(health({'x':2,'y':2,'yaw':2}))['limits'],{'x':.4,'y':.1,'yaw':.8})
    def test_legacy_guard_uses_actual_old_caps(self):
        h=health();h['guard']={'limits':{'max_linear_x':.15,'max_linear_y':.1,'max_angular_z':.4}}
        profile=manual_speed_profile(h)
        self.assertTrue(profile['legacy_guard']);self.assertEqual(profile['limits']['x'],.15)
    def test_stale_unready_and_invalid_guard_metadata_disable_nonzero(self):
        for change in [{'guard_age':.6},{'guard_age':float('nan')},{'guard_ready':False},{'guard_age':None},{'connected':False},{'guard':[]},{'guard':{'mode_limits':[]}}]:
            with self.subTest(change=change):self.assertFalse(manual_speed_profile(dict(health(),**change))['available'])
        for value in [None,True,0,-1,float('nan'),'0.4']:
            with self.subTest(value=value):self.assertFalse(manual_speed_profile(health({'x':value,'y':.1,'yaw':.8}))['available'])
    def test_demo_and_lower_configured_guard_caps(self):
        self.assertTrue(manual_speed_profile({},demo=True)['available'])
        self.assertEqual(manual_speed_profile(health({'x':.08,'y':.05,'yaw':.2}))['limits']['x'],.08)


class ManualSpeedApiTests(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory();self.app=ConsoleApp(self.directory.name)
        self.app.robot_mode='mapping';self.app.backend.set_robot_mode('mapping');self.app.set_motion(True)
        self.lease=self.app.command('/api/control/claim',{});self.app.mode='ros'
    def tearDown(self):self.app.close();self.directory.cleanup()
    def test_manual_rejections_explain_the_health_sample_and_throttle_identical_events(self):
        guard = {'sequence': 27, 'reason': 'depth_not_ready', 'depth_required': True}
        cases = [
            ({'connected': False}, 'bridge_disconnected', 'ROS'),
            ({'guard_age': None}, 'guard_missing', '尚未收到'),
            ({'guard_age': 0.65}, 'guard_stale', '0.65'),
            ({'guard_age': 0.05}, 'guard_not_ready', 'depth_not_ready'),
        ]
        for overrides, cause, message in cases:
            state = {**health(), 'guard_ready': False, 'guard': guard, **overrides}
            with self.subTest(cause=cause), patch.object(self.app, 'health', return_value=state):
                for _ in range(2):
                    with self.assertRaisesRegex(RequestError, message):
                        self.app.command('/api/teleop', {**self.lease, 'x': 0.1})
                events = [e for e in self.app.events if e['type'] == 'manual_control_blocked' and e['cause'] == cause]
                self.assertEqual(len(events), 1)
                self.assertEqual(events[0]['guard_sequence'], 27)
                self.assertEqual(events[0]['guard_age'], state['guard_age'])
                self.assertEqual(self.app.backend.velocity, (0.0, 0.0, 0.0))

    def test_new_range_is_accepted_only_with_fresh_matching_guard(self):
        self.app.robot_mode='navigation'
        with patch.object(self.app,'health',return_value=health()):
            self.app.command('/api/teleop',{**self.lease,'x':.4,'yaw':.8})
            self.assertEqual(self.app.backend.velocity,(.4,0,.8))
            with self.assertRaises(RequestError):self.app.command('/api/teleop',{**self.lease,'x':.41})
            self.assertEqual(self.app.backend.control_mode,'idle')
    def test_mapping_caps_are_enforced_in_api_and_reported_to_browser(self):
        with patch.object(self.app,'health',return_value=health()):
            self.assertEqual(self.app.snapshot()['manual_speed']['limits']['yaw'],.35)
            self.app.command('/api/teleop',{**self.lease,'x':.25,'yaw':.35})
            self.assertEqual(self.app.backend.velocity,(.25,0,.35))
            with self.assertRaises(RequestError):self.app.command('/api/teleop',{**self.lease,'yaw':.36})
            self.assertEqual(self.app.backend.control_mode,'idle')
    def test_legacy_and_lower_guard_limits_cannot_be_bypassed(self):
        for limit in [.15,.08]:
            with patch.object(self.app,'health',return_value=health({'x':limit,'y':.1,'yaw':.4})):
                with self.assertRaises(RequestError):self.app.command('/api/teleop',{**self.lease,'x':.20})
    def test_stale_caps_reject_motion_but_allow_zero_and_release(self):
        h=health();h['guard_age']=.7
        with patch.object(self.app,'health',return_value=h):
            with self.assertRaises(RequestError):self.app.command('/api/teleop',{**self.lease,'x':.1})
            self.app.command('/api/teleop',{**self.lease,'x':0})
            self.assertTrue(self.app.command('/api/control/release',self.lease)['released'])


class FakeTwist:
    def __init__(self):self.linear=SimpleNamespace(x=0.,y=0.);self.angular=SimpleNamespace(z=0.)


class GuardModeSpeedTests(unittest.TestCase):
    def tick(self,mode,values=(.35,0,.7),age=0):
        settings={'mode_timeout':.5,'nav_timeout':.35,'manual_timeout':.5,'max_linear_x':.15,'max_linear_y':.1,'max_angular_z':.4,'manual_max_linear_x':.4,'manual_max_linear_y':.1,'manual_max_angular_z':.8}
        guard=SimpleNamespace(_lock=threading.RLock(),_settings=settings,_mode=mode,_mode_at=10.,_input_at={'nav':None,'manual':None},_inputs={'nav':None,'manual':None},_invalid_input={'nav':False,'manual':False},_sequence=0,output=Mock(),status=Mock(),_last_output=(0,0,0))
        guard._input_at[mode]=10.-age;guard._inputs[mode]=values
        guard._age=VelocityGuard._age;guard.publish_zero=lambda:VelocityGuard.publish_zero(guard);guard._clear_inputs=lambda:VelocityGuard._clear_inputs(guard)
        with patch.object(guard_module,'Twist',FakeTwist,create=True),patch.object(guard_module,'String',lambda:SimpleNamespace(data=''),create=True),patch.object(guard_module.time,'monotonic',return_value=10.):VelocityGuard.tick(guard)
        return guard
    def test_manual_increase_does_not_raise_navigation_output(self):
        self.assertEqual(self.tick('manual')._last_output,(.35,0,.7))
        self.assertEqual(self.tick('nav')._last_output,(.15,0,.4))
    def test_manual_hard_limit_and_status_report_match_actual_clamp(self):
        guard=self.tick('manual',(.9,.9,2))
        self.assertEqual(guard._last_output,(.4,.1,.8))
        import json
        self.assertEqual(json.loads(guard.status.publish.call_args[0][0].data)['mode_limits']['manual'],{'x':.4,'y':.1,'yaw':.8})
    def test_expired_manual_input_still_outputs_zero(self):self.assertEqual(self.tick('manual',age=.6)._last_output,(0,0,0))
    def test_overconfigured_manual_guard_is_still_hard_bounded(self):
        settings={'max_linear_x':.15,'max_linear_y':.1,'max_angular_z':.4,'manual_max_linear_x':2,'manual_max_linear_y':2,'manual_max_angular_z':2}
        self.assertEqual(guard_mode_limits(settings)['manual'],{'x':.4,'y':.1,'yaw':.8})


if __name__=='__main__':unittest.main()
