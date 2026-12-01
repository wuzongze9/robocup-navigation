"""Queue ownership and cancellation regressions; no ROS or robot required."""

from copy import deepcopy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws" / "src" / "robocup_navigation"))
from robocup_navigation.core import TaskEngine


class ControlledBackend:
    def __init__(self):
        self.sent = []
        self.callbacks = []
        self.cancellations = 0

    def send(self, goal, callback):
        self.sent.append(deepcopy(goal))
        self.callbacks.append(callback)

    def cancel(self):
        self.cancellations += 1


def goals(count=3):
    return [{"id": str(i), "x": float(i), "y": 0.0, "yaw": 0.0,
             "map_id": "map_a", "frame_id": "map"} for i in range(count)]


class NavigationTaskTests(unittest.TestCase):
    def setUp(self):
        self.backend = ControlledBackend()
        self.events = []
        self.engine = TaskEngine(self.backend.send, self.backend.cancel, self.events.append)

    def test_runs_each_goal_once_and_never_loops(self):
        self.engine.start("map_a", goals())
        for i in range(3):
            self.assertEqual(len(self.backend.sent), i + 1)
            self.backend.callbacks[i]("succeeded", {"result": i})
        result = self.engine.snapshot()
        self.assertEqual(result["state"], "succeeded")
        self.assertEqual(result["index"], 3)
        self.assertEqual(len(result["completed"]), 3)
        self.assertEqual(result["completed"][2]["detail"], {"result": 2})
        self.backend.callbacks[-1]("succeeded", {})
        self.assertEqual(len(self.backend.sent), 3)
        self.assertFalse(self.engine.is_busy())

    def test_inline_backend_does_not_recurse_or_leave_task_running(self):
        sent = []

        def synchronous(goal, callback):
            sent.append(goal["id"])
            callback("succeeded", {})

        engine = TaskEngine(synchronous, lambda: None)
        result = engine.start("map_a", goals(1500))
        self.assertEqual(result["state"], "succeeded")
        self.assertEqual(len(sent), 1500)

    def test_task_and_snapshots_are_isolated_from_mutation(self):
        original = goals()
        self.engine.start("map_a", original)
        original[1]["x"] = 500.0
        snapshot = self.engine.snapshot()
        snapshot["waypoints"][1]["x"] = 800.0
        self.backend.sent[0]["x"] = 1000.0
        self.backend.callbacks[0]("succeeded", {})
        self.assertEqual(self.backend.sent[1]["x"], 1.0)
        self.assertEqual(self.engine.snapshot()["completed"][0]["goal"]["x"], 0.0)

    def test_repeated_start_is_rejected_without_replacing_queue(self):
        run = self.engine.start("map_a", goals())["run_id"]
        with self.assertRaises(RuntimeError):
            self.engine.start("map_a", goals(1))
        self.assertEqual(len(self.backend.sent), 1)
        self.assertEqual(self.engine.snapshot()["run_id"], run)

    def test_failed_rejected_and_unrequested_cancellation_never_advance(self):
        for status in ("failed", "aborted", "rejected", "canceled", "unexpected"):
            with self.subTest(status=status):
                backend = ControlledBackend()
                engine = TaskEngine(backend.send, backend.cancel)
                engine.start("map_a", goals())
                backend.callbacks[0](status, {"message": "blocked"})
                state = engine.snapshot()
                self.assertEqual(state["state"], "failed")
                self.assertEqual(state["index"], 0)
                self.assertEqual(state["completed"], [])
                self.assertEqual(len(backend.sent), 1)
                self.assertEqual(state["error"]["status"], status)

    def test_pause_waits_for_ack_then_resume_retries_canceled_goal(self):
        self.engine.start("map_a", goals())
        self.assertEqual(self.engine.pause()["state"], "canceling")
        self.assertEqual(self.backend.cancellations, 1)
        self.engine.pause()
        self.assertEqual(self.backend.cancellations, 1)
        with self.assertRaises(RuntimeError):
            self.engine.resume()
        self.backend.callbacks[0]("canceled", {})
        self.assertEqual(self.engine.snapshot()["state"], "paused")
        self.assertEqual(len(self.backend.sent), 1)
        with self.assertRaises(RuntimeError):
            self.engine.start("map_a", goals())
        self.engine.resume()
        self.assertEqual(self.backend.sent[1]["id"], "0")
        # A duplicate acknowledgement from the first attempt cannot resolve
        # the second attempt of the same waypoint.
        self.backend.callbacks[0]("succeeded", {})
        self.assertEqual(len(self.backend.sent), 2)
        self.assertEqual(self.engine.snapshot()["index"], 0)
        self.backend.callbacks[1]("succeeded", {})
        self.assertEqual(self.backend.sent[2]["id"], "1")

    def test_success_racing_pause_is_credited_but_does_not_dispatch_next(self):
        self.engine.start("map_a", goals())
        self.engine.pause()
        self.backend.callbacks[0]("succeeded", {"message": "already arrived"})
        result = self.engine.snapshot()
        self.assertEqual(result["state"], "paused")
        self.assertEqual(result["index"], 1)
        self.assertEqual(len(result["completed"]), 1)
        self.assertEqual(len(self.backend.sent), 1)
        self.engine.resume()
        self.assertEqual(self.backend.sent[1]["id"], "1")

    def test_success_on_final_point_during_pause_needs_resume_to_finish(self):
        self.engine.start("map_a", goals(1))
        self.engine.pause()
        self.backend.callbacks[0]("succeeded", {})
        self.assertEqual(self.engine.snapshot()["state"], "paused")
        self.assertEqual(self.engine.resume()["state"], "succeeded")
        self.assertEqual(len(self.backend.sent), 1)

    def test_failure_during_pause_is_not_hidden_as_a_successful_pause(self):
        self.engine.start("map_a", goals())
        self.engine.pause()
        self.backend.callbacks[0]("aborted", {"message": "localization lost"})
        self.assertEqual(self.engine.snapshot()["state"], "failed")
        self.assertEqual(len(self.backend.sent), 1)

    def test_stop_clears_queue_and_old_result_cannot_affect_a_new_run(self):
        first_run = self.engine.start("map_a", goals())["run_id"]
        stopped = self.engine.stop()
        self.assertEqual(stopped["state"], "stopped")
        self.assertEqual(stopped["total"], 0)
        self.assertIsNone(stopped["current_goal"])
        self.assertEqual(self.backend.cancellations, 1)
        self.backend.callbacks[0]("succeeded", {})
        self.assertEqual(len(self.backend.sent), 1)
        second_run = self.engine.start("map_a", goals(1))["run_id"]
        self.assertNotEqual(first_run, second_run)
        self.backend.callbacks[0]("aborted", {})
        self.assertEqual(self.engine.snapshot()["state"], "running")
        self.backend.callbacks[1]("succeeded", {})
        self.assertEqual(self.engine.snapshot()["state"], "succeeded")

    def test_inline_cancel_callback_cannot_advance_stopped_task(self):
        def cancel_inline():
            self.backend.cancellations += 1
            self.backend.callbacks[-1]("succeeded", {})

        engine = TaskEngine(self.backend.send, cancel_inline)
        engine.start("map_a", goals())
        engine.stop()
        self.assertEqual(engine.snapshot()["state"], "stopped")
        self.assertEqual(len(self.backend.sent), 1)

    def test_submission_exception_and_cancel_exception_have_explicit_errors(self):
        def broken_send(goal, callback):
            raise RuntimeError("action server unavailable")

        engine = TaskEngine(broken_send, lambda: None)
        self.assertEqual(engine.start("map_a", goals())["state"], "failed")
        self.assertIn("unavailable", engine.snapshot()["error"]["message"])

        def broken_cancel():
            raise RuntimeError("cancel service unavailable")

        engine = TaskEngine(self.backend.send, broken_cancel)
        engine.start("map_a", goals())
        self.assertEqual(engine.pause()["state"], "failed")
        self.assertEqual(engine.snapshot()["error"]["status"], "cancel_error")
        self.backend.callbacks[-1]("succeeded", {})
        self.assertEqual(engine.snapshot()["state"], "failed")

    def test_cross_map_or_frame_queue_is_rejected_before_submission(self):
        for changes in ({"map_id": "other_map"}, {"frame_id": "odom"}):
            sequence = goals()
            sequence[1].update(changes)
            with self.assertRaises(ValueError):
                self.engine.start("map_a", sequence)
        self.assertEqual(self.backend.sent, [])


if __name__ == "__main__":
    unittest.main()
