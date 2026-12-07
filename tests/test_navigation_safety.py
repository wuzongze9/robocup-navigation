"""Concurrency and failure-cleanup regressions without ROS or physical motion."""

from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws" / "src" / "robocup_navigation"))
from robocup_navigation.server import ConsoleApp, RequestError
from robocup_navigation.processes import ProcessManager
import robocup_navigation.processes as processes_module


class MonitorPolicyTests(unittest.TestCase):
    def test_sampled_running_state_never_grants_motion_permission(self):
        backend = SimpleNamespace(set_control_mode=Mock())
        app = SimpleNamespace(
            closed=SimpleNamespace(wait=Mock(side_effect=[False, True])),
            lock=threading.RLock(), task=SimpleNamespace(snapshot=lambda: {"state": "running"}),
            owner=None, owner_token=None, owner_updated=0.0, manual_updated=0.0,
            backend=backend, health=lambda: {"localization_ready": True, "guard_ready": True},
            mode_error=None, _search_tick=lambda: None,
        )
        app._idle_best_effort = lambda: ConsoleApp._idle_best_effort(app)
        ConsoleApp._monitor(app)
        backend.set_control_mode.assert_not_called()

    def test_executor_failure_does_not_kill_monitor_or_skip_cleanup(self):
        backend = SimpleNamespace(set_control_mode=Mock(side_effect=RuntimeError("executor lost")), close=Mock())
        events = []
        app = SimpleNamespace(
            closed=SimpleNamespace(wait=Mock(side_effect=[False, False, True])),
            lock=threading.RLock(), task=SimpleNamespace(snapshot=lambda: {"state": "idle"}),
            owner=None, owner_token=None, owner_updated=0.0, manual_updated=0.0,
            backend=backend, mode_error=None,
        )
        app._idle_best_effort = lambda: ConsoleApp._idle_best_effort(app)
        ConsoleApp._monitor(app)
        self.assertIn("executor lost", app.mode_error)
        self.assertEqual(app.closed.wait.call_count, 3)
        app.motion_lock = threading.RLock()
        app.motion_enabled = True
        app.closed = threading.Event()
        app.task = SimpleNamespace(stop=Mock(side_effect=RuntimeError("cancel failed")))
        app.monitor = SimpleNamespace(join=Mock())
        app.mode_thread = None
        app.processes = SimpleNamespace(close=Mock(side_effect=RuntimeError("group failed")))
        app.event = lambda *args: events.append(args)
        ConsoleApp.close(app)
        app.task.stop.assert_called_once()
        app.processes.close.assert_called_once()
        backend.close.assert_called_once()
        self.assertEqual(events[0][0], "shutdown_error")


class ModeAndControlTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(self.temporary.name)

    def tearDown(self):
        self.app.close()
        self.temporary.cleanup()

    def test_two_simultaneous_mode_requests_start_only_one_transition(self):
        barrier = threading.Barrier(3)
        release = threading.Event()
        real_snapshot = self.app.backend.snapshot
        results = []

        def slow_snapshot():
            time.sleep(0.04)
            return real_snapshot()

        def switch(*args):
            release.wait(timeout=2)

        def request():
            barrier.wait(timeout=2)
            try:
                self.app.change_mode("mapping")
                results.append("accepted")
            except RequestError as error:
                results.append(error.status)

        with patch.object(self.app.backend, "snapshot", side_effect=slow_snapshot), patch.object(self.app.processes, "switch", side_effect=switch) as switch_mock:
            workers = [threading.Thread(target=request) for _ in range(2)]
            for worker in workers:
                worker.start()
            barrier.wait(timeout=2)
            for worker in workers:
                worker.join(timeout=2)
            release.set()
            self.app.mode_thread.join(timeout=2)
            self.assertEqual(results.count("accepted"), 1)
            self.assertEqual(results.count(409), 1)
            switch_mock.assert_called_once()

    def test_existing_manual_lease_cannot_move_during_mode_transition(self):
        self.app.robot_mode = "mapping"
        self.app.command("/api/motion", {"enabled": True})
        lease = self.app.command("/api/control/claim", {})
        self.app.robot_mode = "transition"
        with self.assertRaises(RequestError):
            self.app.command("/api/teleop", {**lease, "x": 0.1})
        self.assertEqual(self.app.backend.control_mode, "idle")

    def test_unconfirmed_cancel_blocks_manual_even_with_healthy_graph(self):
        self.app.robot_mode = "mapping"
        self.app.command("/api/motion", {"enabled": True})
        snapshot = {**self.app.backend.snapshot(), "cancel_unconfirmed": True}
        with patch.object(self.app.backend, "snapshot", return_value=snapshot):
            with self.assertRaisesRegex(RequestError, "取消未确认"):
                self.app.command("/api/control/claim", {})


class ProcessOwnershipTests(unittest.TestCase):
    def test_exited_launch_leader_does_not_leave_its_child_group(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = ProcessManager(Path(directory))
            leader = SimpleNamespace(pid=4321, poll=Mock(return_value=0), wait=Mock())
            manager.processes["navigation"] = leader
            alive = {"value": True}
            with patch.object(manager, "_group_alive", side_effect=lambda *args: alive["value"]), patch.object(processes_module.os, "killpg", side_effect=lambda *args: alive.update(value=False), create=True) as terminate, patch.object(processes_module.signal, "SIGKILL", 9, create=True):
                manager._stop("navigation")
            terminate.assert_called_once_with(4321, processes_module.signal.SIGINT)
            self.assertNotIn("navigation", manager.processes)


if __name__ == "__main__":
    unittest.main()
