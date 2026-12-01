"""Offline adapter-state regressions; these do not run ROS, DDS, or hardware."""

from pathlib import Path
import sys
import threading
import unittest
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'robot_ws' / 'src' / 'robocup_navigation'))

from robocup_navigation.ros_backend import RosBackend, _PendingGoal


class _FakeNode:
    """Record permission publication; do not create any ROS publishers."""

    def __init__(self):
        self.modes = []
        self.manual = []
        self.navigator = SimpleNamespace(server_is_ready=lambda: True)

    def publish_mode(self, mode):
        self.modes.append(mode)

    def publish_manual(self, x, y, yaw):
        self.manual.append((x, y, yaw))


class _FakeAcceptedHandle:
    accepted = True

    def __init__(self):
        self.cancellations = 0

    def cancel_goal_async(self):
        self.cancellations += 1


class RosBackendPermissionTests(unittest.TestCase):
    """Exercise only Python state transitions with a standalone backend."""

    def make_backend(self):
        backend = RosBackend('.')
        backend._started = True
        backend._node = _FakeNode()
        backend._thread = SimpleNamespace(is_alive=lambda: True)
        return backend

    def pending(self, backend):
        callback_done = threading.Event()
        results = []

        def callback(status, detail):
            results.append((status, detail))
            callback_done.set()

        pending = _PendingGoal({'id': 'old', 'token': 'old-token', 'map_id': 'map-a'}, callback)
        backend._active = pending
        backend._mode = 'nav'
        return pending, results, callback_done

    def timeout(self, backend, pending):
        backend._finish(pending, 'ERROR', {'phase': 'cancel_timeout', 'cancel_confirmed': False,
                                           'reason': 'No terminal result after cancellation.'})

    def test_pending_cancellation_cannot_reopen_nav_permission(self):
        backend = self.make_backend()
        pending, results, unused = self.pending(backend)
        backend.cancel_goal()
        self.assertTrue(pending.cancel_requested)
        self.assertIsNotNone(pending.cancel_at)
        with self.assertRaisesRegex(RuntimeError, 'cancellation is still pending'):
            backend.set_control_mode('nav')
        self.assertEqual(backend._mode, 'idle')
        self.assertEqual(backend._node.modes[-1], 'idle')
        self.assertEqual(results, [])

    def test_timeout_latch_blocks_all_motion_and_new_goals(self):
        backend = self.make_backend()
        pending, results, callback_done = self.pending(backend)
        self.timeout(backend, pending)
        self.assertTrue(callback_done.wait(1.0))
        snapshot = backend.snapshot()
        self.assertFalse(snapshot['active_goal'])
        self.assertTrue(snapshot['cancel_unconfirmed'])
        self.assertEqual(snapshot['fault']['code'], 'cancel_unconfirmed')
        self.assertTrue(snapshot['fault']['requires_mode_restart'])
        self.assertFalse(snapshot['localization_ready'])
        self.assertEqual(results[0][0], 'ERROR')
        self.assertFalse(results[0][1]['cancel_confirmed'])
        for mode in ('manual', 'nav'):
            with self.subTest(mode=mode), self.assertRaisesRegex(RuntimeError, 'restart the managed mode'):
                backend.set_control_mode(mode)
        with self.assertRaisesRegex(RuntimeError, 'restart the managed mode'):
            backend.send_goal({'x': 1, 'y': 2, 'yaw': 0}, lambda *args: None)
        backend.set_control_mode('idle')
        self.assertEqual(backend._mode, 'idle')

    def test_invalidating_map_does_not_acknowledge_unknown_cancel(self):
        backend = self.make_backend()
        pending, unused_results, callback_done = self.pending(backend)
        self.timeout(backend, pending)
        self.assertTrue(callback_done.wait(1.0))
        backend.invalidate_localization()
        self.assertTrue(backend.snapshot()['cancel_unconfirmed'])
        backend.acknowledge_mode_restart()
        self.assertFalse(backend.snapshot()['cancel_unconfirmed'])
        self.assertIsNone(backend.snapshot()['fault'])
        backend.set_control_mode('nav')
        self.assertEqual(backend._mode, 'nav')

    def test_restart_ack_requires_no_active_goal_and_idle(self):
        backend = self.make_backend()
        pending, unused_results, unused_done = self.pending(backend)
        backend._cancel_unconfirmed = True
        with self.assertRaisesRegex(RuntimeError, 'only while idle'):
            backend.acknowledge_mode_restart()
        backend._active = None
        with self.assertRaisesRegex(RuntimeError, 'only while idle'):
            backend.acknowledge_mode_restart()
        self.assertTrue(backend._cancel_unconfirmed)

    def test_late_old_results_cannot_change_a_new_goal_or_its_permission(self):
        backend = self.make_backend()
        old, old_results, old_done = self.pending(backend)
        self.timeout(backend, old)
        self.assertTrue(old_done.wait(1.0))
        backend.acknowledge_mode_restart()
        new = _PendingGoal({'id': 'new'}, lambda *args: self.fail('Old result completed the new goal'))
        backend._active = new
        backend.set_control_mode('nav')
        backend._finish(old, 'SUCCEEDED', {'ros_status': 4})
        self.timeout(backend, old)
        self.assertIs(backend._active, new)
        self.assertEqual(backend._mode, 'nav')
        self.assertFalse(backend._cancel_unconfirmed)
        self.assertEqual(len(old_results), 1)

    def test_late_acceptance_is_canceled_without_opening_motion(self):
        backend = self.make_backend()
        old, unused_results, old_done = self.pending(backend)
        self.timeout(backend, old)
        self.assertTrue(old_done.wait(1.0))
        handle = _FakeAcceptedHandle()
        backend._on_goal_response(old, SimpleNamespace(result=lambda: handle))
        self.assertEqual(handle.cancellations, 1)
        self.assertEqual(backend._mode, 'idle')
        self.assertTrue(backend._cancel_unconfirmed)
        self.assertIsNone(backend._active)

    def test_real_terminal_result_wins_before_timeout_without_false_fault(self):
        backend = self.make_backend()
        pending, results, done = self.pending(backend)
        backend._finish(pending, 'CANCELED', {'ros_status': 5})
        self.assertTrue(done.wait(1.0))
        self.timeout(backend, pending)
        self.assertFalse(backend._cancel_unconfirmed)
        self.assertEqual(len(results), 1)
        self.assertEqual(results[0][0], 'CANCELED')

    def test_terminal_race_delivers_once_and_callback_does_not_hold_backend_lock(self):
        backend = self.make_backend()
        delivered = []
        done = threading.Event()

        def callback(status, detail):
            # Probe from another thread: RLock re-entry by a synchronous
            # callback would otherwise conceal a lock-order regression.
            acquisitions = []

            def probe():
                acquired = backend._lock.acquire(timeout=0.5)
                if acquired:
                    backend._lock.release()
                acquisitions.append(acquired)

            probe_thread = threading.Thread(target=probe)
            probe_thread.start()
            probe_thread.join(timeout=1.0)
            delivered.append((status, acquisitions == [True]))
            done.set()

        pending = _PendingGoal({'id': 'racing'}, callback)
        backend._active = pending
        backend._mode = 'nav'
        barrier = threading.Barrier(3)

        def finish(status):
            barrier.wait()
            if status == 'ERROR':
                self.timeout(backend, pending)
            else:
                backend._finish(pending, status, {'ros_status': 4})

        threads = [threading.Thread(target=finish, args=(status,)) for status in ('ERROR', 'SUCCEEDED')]
        for thread in threads:
            thread.start()
        barrier.wait()
        for thread in threads:
            thread.join(timeout=1.0)
            self.assertFalse(thread.is_alive())
        self.assertTrue(done.wait(1.0))
        self.assertEqual(len(delivered), 1)
        self.assertTrue(delivered[0][1], 'User callback was delivered while the backend lock was held')
        self.assertEqual(backend._cancel_unconfirmed, delivered[0][0] == 'ERROR')
        self.assertIsNone(backend._active)
        self.assertEqual(backend._mode, 'idle')


if __name__ == '__main__':
    unittest.main()
