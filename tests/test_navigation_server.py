"""Exercise integrated API state, authorization and motion ownership offline."""

from pathlib import Path
import json
import sys
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws" / "src" / "robocup_navigation"))
from robocup_navigation.server import ConsoleApp, ConsoleHTTPServer, RequestError


class NavigationApplicationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(self.temporary.name)

    def tearDown(self):
        self.app.close()
        self.temporary.cleanup()

    def wait(self, predicate, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        self.fail("Offline application did not reach the expected state")

    def ready(self):
        self.app.command("/api/mode", {"mode": "navigation"})
        self.wait(lambda: self.app.robot_mode == "navigation")
        self.assertFalse(self.app.health()["localization_ready"])
        self.app.command("/api/initial-pose", {"x": 1.5, "y": 1.5, "yaw": 0})
        self.assertTrue(self.app.health()["localization_ready"])
        self.app.command("/api/motion", {"enabled": True})

    def route(self):
        points = [self.app.store.save_waypoint(self.app.active_map_id,
                  {"name": f"目标{i}", "role": "goal", "x": 2 + i * 0.2, "y": 2, "yaw": 0}) for i in range(3)]
        return {"map_id": self.app.active_map_id, "waypoint_ids": [point["id"] for point in points]}

    def test_start_requires_mode_and_current_map_initialization(self):
        route = self.route()
        with self.assertRaises(RequestError):
            self.app.command("/api/tasks/start", route)
        self.app.command("/api/mode", {"mode": "navigation"})
        self.wait(lambda: self.app.robot_mode == "navigation")
        with self.assertRaises(RequestError):
            self.app.command("/api/tasks/start", route)

    def test_three_goals_execute_once_and_edit_is_locked(self):
        self.ready()
        route = self.route()
        preview = self.app.command("/api/tasks/preview", route)
        self.assertTrue(preview["valid"])
        self.assertEqual(len(preview["paths"]), 3)
        self.app.command("/api/tasks/start", route)
        with self.assertRaises(RequestError):
            self.app.command("/api/waypoints", {"map_id": self.app.active_map_id, "name": "编辑", "x": 2, "y": 2, "yaw": 0})
        self.wait(lambda: self.app.task.snapshot()["state"] == "succeeded")
        snapshot = self.app.task.snapshot()
        self.assertEqual(snapshot["index"], 3)
        self.assertEqual(len(snapshot["completed"]), 3)
        time.sleep(0.2)
        self.assertEqual(self.app.task.snapshot(), snapshot)

    def test_pause_resume_and_stop_do_not_create_a_loop(self):
        self.ready()
        route = self.route()
        self.app.command("/api/tasks/start", route)
        self.app.command("/api/tasks/pause", {})
        self.wait(lambda: self.app.task.snapshot()["state"] == "paused")
        self.app.command("/api/tasks/resume", {})
        self.app.command("/api/tasks/stop", {})
        time.sleep(0.2)
        self.assertEqual(self.app.task.snapshot()["state"], "stopped")
        self.assertEqual(self.app.task.snapshot()["total"], 0)

    def test_map_switch_invalidates_localization_and_old_points(self):
        self.ready()
        old = self.route()
        other = self.app.store.save_grid("另一张图", self.app.backend.get_map())
        self.app.command("/api/mode", {"mode": "idle"})
        self.wait(lambda: self.app.robot_mode == "idle")
        self.app.command("/api/maps/select", {"map_id": other["id"]})
        self.assertFalse(self.app.health()["localization_ready"])
        with self.assertRaises(RequestError):
            self.app.selected_points(old)

    def test_manual_control_is_exclusive_and_expires(self):
        self.app.command("/api/mode", {"mode": "mapping"})
        self.wait(lambda: self.app.robot_mode == "mapping")
        self.app.command("/api/motion", {"enabled": True})
        lease = self.app.command("/api/control/claim", {})
        with self.assertRaises(RequestError):
            self.app.command("/api/control/claim", {})
        with self.assertRaises(RequestError):
            self.app.command("/api/teleop", {**lease, "x": 0.41})
        self.app.command("/api/teleop", {**lease, "x": 0.1, "y": 0, "yaw": 0})
        time.sleep(0.15)
        self.assertTrue(self.app.snapshot()["control"]["teleop_active"])
        time.sleep(0.4)
        self.assertFalse(self.app.snapshot()["control"]["teleop_active"])
        self.assertEqual(self.app.backend.control_mode, "idle")
        self.app.command("/api/control/release", lease)
        self.assertIsNone(self.app.snapshot()["control"]["owner"])


class NavigationHTTPTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(self.temporary.name, access_key="test-access-key")
        self.server = ConsoleHTTPServer(("127.0.0.1", 0), self.app)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = "http://127.0.0.1:" + str(self.server.server_port)

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
        self.app.close()
        self.temporary.cleanup()

    def request(self, path, data=None, headers=None):
        req = Request(self.base + path, data=json.dumps(data).encode() if data is not None else None,
                      headers={"Content-Type": "application/json", **(headers or {})})
        try:
            with urlopen(req, timeout=5) as response:
                return response.status, json.loads(response.read())
        except HTTPError as error:
            return error.code, json.loads(error.read())

    def test_session_requires_access_key_and_mutation_requires_token(self):
        status, result = self.request("/api/session")
        self.assertEqual(status, 401)
        self.assertTrue(result["requires_access_key"])
        headers = {"X-RoboCup-Access-Key": "test-access-key"}
        status, result = self.request("/api/session", headers=headers)
        self.assertEqual(status, 200)
        self.assertIn("token", result)
        status, _ = self.request("/api/tasks/stop", {}, headers)
        self.assertEqual(status, 403)
        headers["X-RoboCup-Token"] = result["token"]
        status, stopped = self.request("/api/tasks/stop", {}, headers)
        self.assertEqual(status, 200)
        self.assertEqual(stopped["state"], "stopped")

    def test_cross_origin_and_nonfinite_pose_are_rejected(self):
        headers = {"X-RoboCup-Access-Key": "test-access-key", "X-RoboCup-Token": self.app.token,
                   "Origin": "http://another-device.invalid"}
        status, _ = self.request("/api/tasks/stop", {}, headers)
        self.assertEqual(status, 403)
        headers.pop("Origin")
        self.app.change_mode("navigation")
        deadline = time.monotonic() + 1
        while self.app.robot_mode == "transition" and time.monotonic() < deadline:
            time.sleep(0.01)
        status, _ = self.request("/api/initial-pose", {"x": float("nan"), "y": 1, "yaw": 0}, headers)
        self.assertEqual(status, 400)

    def test_search_preview_requires_access_and_rejects_old_map_frames(self):
        frame={"map_id":self.app.active_map_id,"epoch":self.app.scan_epoch(),
               "stamp_ns":time.time_ns(),"image":"data:image/jpeg;base64,/9j/2Q=="}
        self.app.backend.search_preview=lambda:dict(frame)
        for headers in ({},{"X-RoboCup-Access-Key":"wrong"}):
            status,result=self.request("/api/search/frame",headers=headers)
            self.assertEqual(status,401)
            self.assertNotIn("image",result)
        headers={"X-RoboCup-Access-Key":"test-access-key"}
        status,result=self.request("/api/search/frame",headers=headers)
        self.assertEqual(status,200)
        self.assertEqual(result["image"],frame["image"])
        frame["map_id"]="previous-map"
        self.assertIsNone(self.request("/api/search/frame",headers=headers)[1]["image"])

    def test_logs_export_is_authenticated_and_contains_recorded_events(self):
        status, _ = self.request("/api/logs")
        self.assertEqual(status, 401)
        self.app.event("acceptance_marker", "offline export check")
        status, result = self.request("/api/logs", headers={"X-RoboCup-Access-Key": "test-access-key"})
        self.assertEqual(status, 200)
        self.assertTrue(any(event["type"] == "acceptance_marker" for event in result["events"]))
        self.assertEqual(result["mode"], "demo")


if __name__ == "__main__":
    unittest.main()
