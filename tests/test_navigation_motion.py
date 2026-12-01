"""Runtime motion permission regressions without ROS or physical motion."""
from pathlib import Path
import json
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'robot_ws/src/robocup_navigation'))
from robocup_navigation.server import ConsoleApp, ConsoleHTTPServer, RequestError
from robocup_navigation.demo_backend import DemoBackend


class MotionPermissionTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(self.directory.name)
        self.skip_close = False

    def tearDown(self):
        if self.skip_close:
            self.app.closed.set()
        else:
            self.app.close()
        self.directory.cleanup()

    def mapping(self):
        self.app.robot_mode = 'mapping'
        self.app.backend.set_robot_mode('mapping')

    def enable(self):
        self.mapping()
        return self.app.command('/api/motion', {'enabled': True})

    def test_default_off_for_demo_and_ros_with_explicit_cli_compatibility(self):
        self.assertFalse(self.app.snapshot()['motion_enabled'])
        self.assertFalse(self.app.snapshot()['motion_control']['can_enable'])
        with tempfile.TemporaryDirectory() as directory:
            with patch('robocup_navigation.ros_backend.RosBackend', return_value=DemoBackend()):
                other = ConsoleApp(directory, mode='ros')
            try:
                self.assertFalse(other.motion_enabled)
            finally:
                other.close()
        with tempfile.TemporaryDirectory() as directory:
            other = ConsoleApp(directory, allow_motion=True)
            try:
                self.assertTrue(other.motion_enabled)
            finally:
                other.close()

    def test_enabled_requires_boolean_not_truthy_values(self):
        self.mapping()
        for value in (None, 0, 1, 'true', [], {}):
            with self.subTest(value=value), self.assertRaises(RequestError) as error:
                self.app.set_motion(value)
            self.assertEqual(error.exception.status, 400)
            self.assertFalse(self.app.motion_enabled)

    def test_mode_sensor_fault_goal_and_task_gates(self):
        for mode in ('idle', 'transition', 'error'):
            self.app.robot_mode = mode
            with self.subTest(mode=mode), self.assertRaises(RequestError):
                self.app.set_motion(True)
        self.mapping()
        health = self.app.backend.snapshot()
        for change in ({'connected': False}, {'guard_ready': False}, {'cancel_unconfirmed': True},
                       {'fault': {'requires_mode_restart': True}}, {'active_goal': True}):
            with self.subTest(change=change), patch.object(self.app.backend, 'snapshot', return_value={**health, **change}):
                self.assertFalse(self.app.motion_control()['can_enable'])
                with self.assertRaises(RequestError):
                    self.app.set_motion(True)
        for state in ('running', 'paused', 'canceling'):
            with self.subTest(task=state), patch.object(self.app.task, 'snapshot', return_value={'state': state}):
                with self.assertRaises(RequestError):
                    self.app.set_motion(True)
        self.assertFalse(self.app.motion_enabled)

    def test_ros_needs_fresh_finite_stationary_odometry(self):
        self.mapping()
        self.app.mode = 'ros'
        health = {**self.app.backend.snapshot(), 'odom_age': .1,
                  'odom_velocity': {'x': 0.0, 'y': 0.0, 'yaw': 0.0}}
        for change in ({'odom_age': None}, {'odom_age': 1.0}, {'odom_age': -1.0}, {'odom_age': float('nan')},
                       {'odom_velocity': None}, {'odom_velocity': {'x': 0, 'y': 0}},
                       {'odom_velocity': {'x': .02, 'y': 0, 'yaw': 0}},
                       {'odom_velocity': {'x': 0, 'y': .01, 'yaw': 0}},
                       {'odom_velocity': {'x': 0, 'y': 0, 'yaw': .02}},
                       {'odom_velocity': {'x': float('nan'), 'y': 0, 'yaw': 0}}):
            with self.subTest(change=change), patch.object(self.app.backend, 'snapshot', return_value={**health, **change}):
                with self.assertRaises(RequestError):
                    self.app.set_motion(True)
        with patch.object(self.app.backend, 'snapshot', return_value=health):
            self.assertTrue(self.app.set_motion(True)['motion_enabled'])

    def test_toggle_preserves_map_mode_and_does_not_send_velocity(self):
        self.mapping()
        before = self.app.backend.get_map()
        with patch.object(self.app.processes, 'switch') as switch, patch.object(self.app.backend, 'teleop') as drive:
            self.assertTrue(self.app.set_motion(True)['motion_enabled'])
            self.assertFalse(self.app.set_motion(False)['motion_enabled'])
            switch.assert_not_called()
            drive.assert_not_called()
        self.assertEqual(self.app.robot_mode, 'mapping')
        self.assertEqual(self.app.backend.get_map(), before)
        self.assertEqual(self.app.backend.control_mode, 'idle')

    def test_disable_revokes_owner_and_old_lease_after_rearm(self):
        self.enable()
        lease = self.app.command('/api/control/claim', {})
        with self.assertRaises(RequestError):
            self.app.set_motion(True)
        self.app.command('/api/teleop', {**lease, 'x': .1})
        self.app.set_motion(False)
        self.assertIsNone(self.app.owner)
        self.assertEqual(self.app.backend.velocity, (0, 0, 0))
        self.app.set_motion(True)
        with self.assertRaises(RequestError):
            self.app.command('/api/teleop', {**lease, 'x': .1})
        self.assertEqual(self.app.backend.control_mode, 'idle')

    def test_disable_stays_off_when_idle_and_cancel_fail(self):
        self.enable()
        lease = self.app.command('/api/control/claim', {})
        with patch.object(self.app.backend, 'set_control_mode', side_effect=RuntimeError('executor failed')), \
             patch.object(self.app.task, 'stop', side_effect=RuntimeError('cancel failed')):
            result = self.app.set_motion(False)
            self.assertFalse(result['motion_enabled'])
            self.assertEqual(len(result['warnings']), 2)
            self.assertIsNone(self.app.owner)
            with self.assertRaises(RequestError):
                self.app.command('/api/teleop', {**lease, 'x': .1})
        self.assertFalse(self.app.motion_enabled)

    def test_disable_waits_for_manual_request_then_removes_its_velocity(self):
        self.enable()
        lease = self.app.command('/api/control/claim', {})
        entered, release = threading.Event(), threading.Event()
        actual = self.app.backend.teleop
        failures = []
        def delayed(*values):
            entered.set()
            if not release.wait(2):
                raise RuntimeError('test coordination timeout')
            actual(*values)
        def drive():
            try:
                self.app.command('/api/teleop', {**lease, 'x': .1})
            except Exception as error:
                failures.append(error)
        with patch.object(self.app.backend, 'teleop', side_effect=delayed):
            worker = threading.Thread(target=drive, daemon=True)
            stopper = threading.Thread(target=lambda: self.app.set_motion(False), daemon=True)
            worker.start()
            self.assertTrue(entered.wait(1))
            stopper.start()
            release.set()
            worker.join(2); stopper.join(2)
            self.assertFalse(worker.is_alive() or stopper.is_alive())
        self.assertFalse(failures)
        self.assertFalse(self.app.motion_enabled)
        self.assertIsNone(self.app.owner)
        self.assertEqual(self.app.backend.velocity, (0, 0, 0))

    def test_disable_and_goal_callback_do_not_deadlock_or_submit_after_off(self):
        self.app.robot_mode = 'navigation'
        self.app.backend.set_robot_mode('navigation')
        self.app.initial_pose_map_id = self.app.active_map_id
        self.app.set_motion(True)
        idle_entered, release_idle, callback_locked = threading.Event(), threading.Event(), threading.Event()
        actual = self.app.backend.set_control_mode
        outcomes, failures = [], []
        def delayed_idle(mode):
            if threading.current_thread().name == 'motion-disable' and mode == 'idle':
                idle_entered.set()
                if not release_idle.wait(2):
                    raise RuntimeError('test coordination timeout')
            actual(mode)
        def disable():
            try:
                self.app.set_motion(False)
            except Exception as error:
                failures.append(error)
        def callback():
            with self.app.task._lock:
                callback_locked.set()
                self.app._send_goal({'map_id': self.app.active_map_id}, lambda status, detail: outcomes.append(status))
        with patch.object(self.app.backend, 'set_control_mode', side_effect=delayed_idle), \
             patch.object(self.app.backend, 'send_goal') as submit:
            stopper = threading.Thread(target=disable, name='motion-disable', daemon=True)
            worker = threading.Thread(target=callback, daemon=True)
            stopper.start()
            self.assertTrue(idle_entered.wait(1))
            worker.start()
            self.assertTrue(callback_locked.wait(1))
            release_idle.set()
            worker.join(2); stopper.join(2)
            self.skip_close = worker.is_alive() or stopper.is_alive()
            self.assertFalse(self.skip_close, 'motion off/callback lock order deadlocked')
            submit.assert_not_called()
        self.assertFalse(failures)
        self.assertEqual(outcomes, ['REJECTED'])
        self.assertFalse(self.app.motion_enabled)


class MotionHTTPTests(unittest.TestCase):
    def test_auth_and_boolean_validation_for_motion_api(self):
        with tempfile.TemporaryDirectory() as directory:
            app = ConsoleApp(directory, access_key='test-only-key')
            server = ConsoleHTTPServer(('127.0.0.1', 0), app)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            def post(body, authenticated=True):
                headers = {'Content-Type': 'application/json', 'X-RoboCup-Access-Key': 'test-only-key'}
                if authenticated:
                    headers['X-RoboCup-Token'] = app.token
                request = Request('http://127.0.0.1:'+str(server.server_port)+'/api/motion',data=json.dumps(body).encode(),headers=headers)
                try:
                    with urlopen(request, timeout=3) as response:
                        return response.status, json.load(response)
                except HTTPError as error:
                    return error.code, json.load(error)
            try:
                app.robot_mode = 'mapping'
                self.assertEqual(post({'enabled': True}, False)[0], 403)
                self.assertEqual(post({'enabled': 'true'})[0], 400)
                status, value = post({'enabled': True})
                self.assertEqual(status, 200)
                self.assertTrue(value['motion_enabled'])
                status, value = post({'enabled': False})
                self.assertEqual(status, 200)
                self.assertFalse(value['motion_enabled'])
            finally:
                server.shutdown(); server.server_close(); thread.join(2); app.close()


if __name__ == '__main__':
    unittest.main()
