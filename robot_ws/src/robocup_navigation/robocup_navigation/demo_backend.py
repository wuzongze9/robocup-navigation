"""Explicit offline simulator for console development; no hardware interfaces."""

from __future__ import annotations

from collections import deque
import copy
import math
import threading
import time

from .scan_view import SCAN_MAX_AGE


def demo_grid() -> dict:
    width, height = 240, 200
    cells = [0] * (width * height)
    for y in range(height):
        for x in range(width):
            boundary = x < 3 or y < 3 or x >= width - 3 or y >= height - 3
            vertical = abs(x - 120) <= 1 and not (35 <= y <= 60 or 140 <= y <= 165)
            horizontal = abs(y - 100) <= 1 and not (35 <= x <= 60 or 175 <= x <= 200)
            if boundary or vertical or horizontal:
                cells[y * width + x] = 100
    return {"width": width, "height": height, "resolution": 0.05,
            "origin": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "data": cells, "frame_id": "map", "demo_only": True}


class DemoBackend:
    def __init__(self, grid: dict | None = None):
        self.lock = threading.RLock()
        self.grid = copy.deepcopy(grid or demo_grid())
        self.pose = {"x": 1.5, "y": 1.5, "yaw": 0.0, "frame_id": "map"}
        self.mode = "idle"
        self.feedback = {}
        self.path = []
        self.control_mode = "idle"
        self.velocity = (0.0, 0.0, 0.0)
        self.last_manual = 0.0
        self.cancel_event = None
        self.closed = threading.Event()
        self.thread = None
        self._scan_cache = None

    def start(self):
        self.thread = threading.Thread(target=self._tick, daemon=True)
        self.thread.start()

    def set_robot_mode(self, mode: str):
        with self.lock:
            self.mode = mode

    def select_grid(self, grid: dict):
        with self.lock:
            self.grid = copy.deepcopy(grid)

    def snapshot(self) -> dict:
        with self.lock:
            return {"connected": True, "localization_ready": self.mode == "navigation",
                    "guard_ready": True, "map_ready": True, "action_ready": self.mode == "navigation",
                    "scan_age": 0.0, "tf_age": 0.0, "odom_age": 0.0,
                    "voltage": None, "pose": dict(self.pose), "path": list(self.path),
                    "feedback": dict(self.feedback), "demo_only": True}

    def get_map(self) -> dict:
        with self.lock:
            return copy.deepcopy(self.grid)

    def _raycast(self):
        """Simulated laser from the demo grid; cached until the pose changes."""
        with self.lock:
            grid, pose = self.grid, dict(self.pose)
        key = (round(pose['x'], 4), round(pose['y'], 4), round(pose['yaw'], 4), id(grid))
        if self._scan_cache is not None and self._scan_cache[0] == key:
            return self._scan_cache[1]
        origin, width, height = grid['origin'], grid['width'], grid['height']
        resolution, data = grid['resolution'], grid['data']
        angle0 = origin.get('yaw', 0.0)
        ca, sa = math.cos(angle0), math.sin(angle0)
        beams, step, max_range = 180, 0.08, 5.0
        points = []
        for index in range(beams):
            angle = pose['yaw'] + index * 2.0 * math.pi / beams
            distance = step
            while distance <= max_range:
                wx = pose['x'] + distance * math.cos(angle)
                wy = pose['y'] + distance * math.sin(angle)
                dx, dy = wx - origin['x'], wy - origin['y']
                cx = math.floor((ca * dx + sa * dy) / resolution)
                cy = math.floor((-sa * dx + ca * dy) / resolution)
                if not (0 <= cx < width and 0 <= cy < height):
                    break
                if data[cy * width + cx] >= 50:
                    points.append((wx, wy))
                    break
                distance += step
        self._scan_cache = (key, points)
        return points

    def scan_snapshot(self, map_id=None, mode='idle', epoch=''):
        """Explicitly simulated laser; never a measurement of the real robot."""
        points = self._raycast()
        with self.lock:
            pose = dict(self.pose)
        cosine, sine = math.cos(-pose['yaw']), math.sin(-pose['yaw'])
        base_points = []
        for wx, wy in points:
            dx, dy = wx - pose['x'], wy - pose['y']
            base_points.append([round(cosine * dx - sine * dy, 3),
                                round(sine * dx + cosine * dy, 3)])
        return {'epoch': epoch, 'map_id': map_id, 'mode': mode,
                'scan_frame': 'demo_laser', 'scan_stamp': None, 'age': 0.0,
                'stationary': True, 'map_tf_ok': True, 'base_tf_ok': True,
                'map_points': [[round(x, 3), round(y, 3)] for x, y in points],
                'base_points': base_points, 'map_key': None,
                'max_age': SCAN_MAX_AGE, 'demo_only': True,
                'reason': '离线演示：激光由演示地图模拟，不是实车测量。'}

    def set_initial_pose(self, pose: dict):
        with self.lock:
            self.pose.update({key: float(pose[key]) for key in ("x", "y", "yaw")})

    def set_control_mode(self, mode: str):
        with self.lock:
            self.control_mode = mode
            if mode != "manual":
                self.velocity = (0.0, 0.0, 0.0)

    def teleop(self, x: float, y: float, yaw: float):
        with self.lock:
            self.velocity = (x, y, yaw)
            self.last_manual = time.monotonic()

    def _tick(self):
        while not self.closed.wait(0.05):
            with self.lock:
                if self.control_mode != "manual" or time.monotonic() - self.last_manual > 0.3:
                    continue
                vx, vy, wz = self.velocity
                theta = self.pose["yaw"]
                self.pose["x"] += (vx * math.cos(theta) - vy * math.sin(theta)) * 0.05
                self.pose["y"] += (vx * math.sin(theta) + vy * math.cos(theta)) * 0.05
                self.pose["yaw"] = math.atan2(math.sin(theta + wz * 0.05), math.cos(theta + wz * 0.05))

    def plan_path(self, start: dict | None, goal: dict, timeout: float = 5.0) -> list[dict]:
        with self.lock:
            grid, pose = self.grid, dict(start or self.pose)
            width, height, resolution = grid["width"], grid["height"], grid["resolution"]
            origin = grid["origin"]
            angle = origin.get("yaw", 0.0)
            c, s = math.cos(angle), math.sin(angle)

            def cell(point):
                dx, dy = point["x"] - origin["x"], point["y"] - origin["y"]
                return math.floor((c * dx + s * dy) / resolution), math.floor((-s * dx + c * dy) / resolution)

            def free(point):
                x, y = point
                return 0 <= x < width and 0 <= y < height and 0 <= grid["data"][y * width + x] < 50

            first, last = cell(pose), cell(goal)
            if not free(first) or not free(last):
                raise ValueError("演示起点或目标不在可通行区域")
            queue, visited = deque([first]), {first: None}
            deadline = time.monotonic() + timeout
            while queue and last not in visited:
                if time.monotonic() > deadline:
                    raise TimeoutError("演示路径检查超时")
                x, y = queue.popleft()
                for point in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                    if point not in visited and free(point):
                        visited[point] = (x, y)
                        queue.append(point)
            if last not in visited:
                raise ValueError("演示地图中目标不可达")
            cells, point = [], last
            while point is not None:
                cells.append(point)
                point = visited[point]
            cells.reverse()
            result = []
            for x, y in cells[::4] + ([cells[-1]] if cells[-1] != cells[::4][-1] else []):
                lx, ly = (x + 0.5) * resolution, (y + 0.5) * resolution
                result.append({"x": origin["x"] + c * lx - s * ly,
                               "y": origin["y"] + s * lx + c * ly})
            return result

    def send_goal(self, goal: dict, on_result):
        self.cancel_goal()
        event = threading.Event()
        self.cancel_event = event

        def work():
            try:
                path = self.plan_path(None, goal)
                with self.lock:
                    self.path = path
                for target in path:
                    if event.wait(0.04):
                        on_result("CANCELED", {"message": "演示目标已取消"})
                        return
                    with self.lock:
                        self.pose.update(target)
                        self.feedback = {"distance_remaining": math.hypot(goal["x"] - target["x"], goal["y"] - target["y"])}
                with self.lock:
                    self.pose.update({key: goal[key] for key in ("x", "y", "yaw")})
                    self.feedback = {"distance_remaining": 0.0}
                on_result("SUCCEEDED", {"message": "离线模拟到达，非实车结果"})
            except Exception as exc:
                on_result("ABORTED", {"message": str(exc)})
        threading.Thread(target=work, daemon=True).start()

    def cancel_goal(self):
        if self.cancel_event is not None:
            self.cancel_event.set()

    def close(self):
        self.cancel_goal()
        self.closed.set()
        if self.thread:
            self.thread.join(timeout=1)
