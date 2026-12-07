"""Local HTTP console; robot motion stays in an explicit, separate ROS backend."""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import ipaddress
import math
import os
from pathlib import Path
import secrets
import signal
import threading
import time
from urllib.parse import parse_qs, unquote, urlsplit
import uuid

from .teleop_policy import GUARD_STATUS_MAX_AGE, manual_speed_profile
from .core import TaskEngine
from .search import SearchSession
from .maps import MapStore
from .demo_backend import DemoBackend, demo_grid
from .processes import ProcessManager, package_root


class RequestError(ValueError):
    def __init__(self, message, status=400):
        super().__init__(message)
        self.status = status


def finite(value, label):
    if isinstance(value, bool):
        raise RequestError(label + "必须是有限数值")
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise RequestError(label + "必须是有限数值") from exc
    if not math.isfinite(number):
        raise RequestError(label + "必须是有限数值")
    return number


class ConsoleApp:
    def __init__(self, data_dir, mode="demo", allow_motion=False, access_key=None, allow_local_access=False, depth_navigation=False):
        self.directory = Path(data_dir).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.mode = mode
        self.motion_enabled = bool(allow_motion)
        self.access_key = access_key
        self.depth_navigation = bool(depth_navigation)
        self.allow_local_access = bool(allow_local_access)
        self.token = secrets.token_urlsafe(32)
        self.session_id = uuid.uuid4().hex[:8]
        self.scan_epoch_counter = 0
        self.lock = threading.RLock()
        self.motion_lock = threading.RLock()
        self.event_lock = threading.RLock()
        self.events = deque(maxlen=200)
        self.log_path = self.directory / "logs" / "events.jsonl"
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.robot_mode = "idle"
        self.mode_error = None
        self.initial_pose_map_id = None
        self.active_map_id = None
        self.owner = None
        self.owner_token = None
        self._manual_health_logged_at = {}
        self.owner_updated = 0.0
        self.manual_updated = 0.0
        self.closed = threading.Event()
        self.mode_thread = None
        self.store = MapStore(self.directory)
        if mode == "demo":
            self.backend = DemoBackend()
            if not self.store.list_maps():
                saved = self.store.save_grid("离线演示场地", demo_grid())
                for name, x, y, role in [
                    ("入口", 1.5, 1.5, "start"), ("客厅", 2.0, 2.0, "goal"),
                    ("卧室", 9.0, 2.0, "goal"), ("餐厅", 9.0, 7.0, "goal"),
                    ("书房", 2.0, 7.0, "goal"), ("出口", 10.8, 1.5, "goal"),
                ]:
                    self.store.save_waypoint(saved["id"], {"name": name, "x": x, "y": y, "yaw": 0.0, "role": role})
        elif mode == "ros":
            from .ros_backend import RosBackend
            self.backend = RosBackend(self.directory)
        else:
            raise ValueError("未知运行模式")
        maps = self.store.list_maps()
        if maps:
            self.active_map_id = maps[0]["id"]
        selection_path = self.directory / "selection.json"
        if selection_path.is_file():
            try:
                selected = json.loads(selection_path.read_text(encoding="utf-8"))["map_id"]
                if any(item["id"] == selected for item in maps):
                    self.active_map_id = selected
            except (OSError, ValueError, KeyError):
                pass
        if mode == "demo" and self.active_map_id:
            self.backend.select_grid(self.store.get_grid(self.active_map_id))
        self.processes = ProcessManager(self.directory, demo=mode == "demo")
        self.processes.depth_enabled = self.depth_navigation
        self.search = SearchSession()
        self.task = TaskEngine(self._send_goal, self._cancel_goal, event_callback=self._task_event)
        self.backend.start()
        self.monitor = threading.Thread(target=self._monitor, daemon=True)
        self.monitor.start()
        self.event("console_started", "离线演示，不连接小车" if mode == "demo" else "车端ROS操作台已启动；尚未启动驱动")

    def event(self, kind, message, **detail):
        value = {"time": datetime.now(timezone.utc).isoformat(), "type": str(kind),
                 "message": str(message), **detail}
        with self.event_lock:
            self.events.append(value)
            with self.log_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(value, ensure_ascii=False, default=str) + "\n")

    def _task_event(self, *args, **kwargs):
        if len(args) == 1 and isinstance(args[0], dict):
            item = args[0]
            labels = {"idle": "等待", "running": "执行中", "canceling": "取消中",
                      "paused": "已暂停", "failed": "失败", "succeeded": "已完成", "stopped": "已终止"}
            label = labels.get(item.get("state"), str(item.get("state", "更新")))
            message = f"任务{label} · {len(item.get('completed', []))}/{item.get('total', 0)}"
            if item.get("current_goal"):
                message += " · " + str(item["current_goal"].get("name", "当前目标"))
            self.event("task_state", message, detail=item)
        else:
            self.event("task", str(args[0]) if args else "任务状态更新", detail={"args": args[1:], **kwargs})

    def _save_selection(self):
        temporary = self.directory / "selection.json.tmp"
        temporary.write_text(json.dumps({"map_id": self.active_map_id}) + "\n", encoding="utf-8")
        os.replace(temporary, self.directory / "selection.json")

    def health(self):
        result = dict(self.backend.snapshot())
        result["depth_required"] = self.depth_navigation and self.robot_mode == "navigation"
        if self.mode == "demo":
            result["depth_ready"] = True
            result["vision_ready"] = True
        result["localization_ready"] = bool(
            result.get("localization_ready") and self.robot_mode == "navigation"
            and self.initial_pose_map_id == self.active_map_id
        )
        return result

    def scan_epoch(self):
        """Identifier for the current laser display context.

        It changes on mode switches, map changes and every accepted initial
        pose, so a late response cannot be drawn onto a different map.
        """
        with self.lock:
            return "%s-%d" % (self.session_id, self.scan_epoch_counter)

    def bump_scan_epoch(self):
        with self.lock:
            self.scan_epoch_counter += 1

    def scan(self):
        """One laser display frame. Read-only: it cannot enable motion."""
        with self.lock:
            map_id, mode = self.active_map_id, self.robot_mode
            epoch = "%s-%d" % (self.session_id, self.scan_epoch_counter)
        return self.backend.scan_snapshot(map_id=map_id, mode=mode, epoch=epoch)

    @staticmethod
    def _stationary_feedback(health):
        velocity, age = health.get("odom_velocity"), health.get("odom_age")
        if not isinstance(velocity, dict) or isinstance(age, bool):
            return None
        try:
            values = tuple(float(velocity[key]) for key in ("x", "y", "yaw"))
            age = float(age)
        except (TypeError, ValueError, KeyError):
            return None
        if not math.isfinite(age) or not 0.0 <= age < 1.0 or not all(math.isfinite(value) for value in values):
            return None
        return abs(values[0]) < 0.01 and abs(values[1]) < 0.01 and abs(values[2]) < 0.02

    @staticmethod
    def _has_motion_fault(health):
        fault = health.get("fault")
        return bool(health.get("cancel_unconfirmed") or
                    (isinstance(fault, dict) and fault.get("requires_mode_restart")))

    @staticmethod
    def _guard_failure(health):
        if not health.get("connected"):
            return "bridge_disconnected", "操作台与车端 ROS 的连接未就绪"
        age = health.get("guard_age")
        if age is None:
            return "guard_missing", "操作台尚未收到速度守护状态"
        if age > GUARD_STATUS_MAX_AGE:
            return "guard_stale", f"速度守护状态已 {age:.2f} 秒未更新（上限 {GUARD_STATUS_MAX_AGE:.2f} 秒）"
        reason = (health.get("guard") or {}).get("reason") or "未提供原因"
        return "guard_not_ready", f"速度守护报告未就绪（{reason}）"

    def _motion_control_locked(self, health=None, task=None):
        if self.closed.is_set():
            reason = "操作台正在关闭"
        elif self.robot_mode not in ("mapping", "navigation"):
            reason = "请先进入建图或导航模式"
        else:
            health = self.health() if health is None else health
            task = self.task.snapshot() if task is None else task
            if self._has_motion_fault(health):
                reason = "导航取消尚未确认，请先停止任务并重新进入工作模式"
            elif task["state"] in ("running", "canceling", "paused"):
                reason = "请先停止当前任务，再启用运动"
            elif self.owner:
                reason = "请先释放手动控制，再启用运动"
            elif health.get("active_goal"):
                reason = "导航动作尚未结束，请等待取消确认"
            elif health.get("depth_required") and not health.get("depth_ready"):
                reason = "深度避障未就绪：" + str((health.get("depth_status") or {}).get("reason") or "等待深度数据与安装校准")
            elif not health.get("connected") or not health.get("guard_ready"):
                _, reason = self._guard_failure(health)
            elif self.mode != "demo" and self._stationary_feedback(health) is not True:
                reason = "等待新鲜的里程计归零反馈，再启用运动"
            else:
                return {"can_enable": True, "reason": "可以启用运动；启用本身不会行驶"}
        return {"can_enable": False, "reason": reason}

    def motion_control(self):
        with self.lock:
            return self._motion_control_locked()

    def set_motion(self, enabled):
        if type(enabled) is not bool:
            raise RequestError("enabled必须是布尔值")
        with self.lock:
            if enabled:
                permission = self._motion_control_locked()
                if not permission["can_enable"]:
                    raise RequestError(permission["reason"], 409)
                with self.motion_lock:
                    self.motion_enabled = False
                    try:
                        self.backend.set_control_mode("idle")
                    except Exception as error:
                        raise RequestError("无法确认空闲控制状态：" + str(error), 409) from error
                    self.motion_enabled = True
                self.event("motion_enabled", "已启用运动许可，等待操作指令")
                return {"motion_enabled": True, "motion_control": self._motion_control_locked()}
            errors = []
            # Release motion_lock before taking TaskEngine's lock: callbacks
            # may already hold the task lock while waiting for motion_lock.
            with self.motion_lock:
                self.motion_enabled = False
                self.owner = self.owner_token = None
                self.owner_updated = self.manual_updated = 0.0
                try:
                    self.backend.set_control_mode("idle")
                except Exception as error:
                    errors.append("撤销控制：" + str(error))
            try:
                self.task.stop()
            except Exception as error:
                errors.append("取消任务：" + str(error))
            self.search.stop(reason="运动已关闭")
            self.event("motion_disabled", "已关闭运动许可，建图模式及地图保持", warnings=errors)
            result = {"motion_enabled": False, "motion_control": self._motion_control_locked()}
            if errors:
                result["warnings"] = errors
            return result

    def _motion_ready(self, navigation=True):
        if self.closed.is_set():
            raise RequestError("操作台正在关闭", 409)
        if not self.motion_enabled:
            raise RequestError("运动尚未启用，请在控制台中启用运动", 409)
        health = self.health()
        if self._has_motion_fault(health):
            raise RequestError("上次导航取消未确认，请先重新进入工作模式再操作", 409)
        if not health.get("connected") or not health.get("guard_ready"):
            cause, reason = self._guard_failure(health)
            if not navigation:
                now = time.monotonic()
                last = self._manual_health_logged_at.get(cause)
                if last is None or now - last >= 5.0:
                    self._manual_health_logged_at[cause] = now
                    guard = health.get("guard") or {}
                    self.event("manual_control_blocked", reason, cause=cause, mode=self.robot_mode,
                               guard_age=health.get("guard_age"), guard_sequence=guard.get("sequence"),
                               guard_reason=guard.get("reason"), guard_depth_required=guard.get("depth_required"),
                               executor_error=(health.get("health_detail") or {}).get("executor_error"))
            raise RequestError(reason, 409)
        if health.get("depth_required") and not health.get("depth_ready"):
            raise RequestError("深度避障未就绪，请检查相机、TF及安装校准", 409)
        if navigation and (not health.get("localization_ready") or not health.get("action_ready")):
            raise RequestError("请先进入导航模式，设置当前地图的初始位姿并等待定位就绪", 409)
        return health

    def search_frame(self):
        value = self.backend.search_preview() if hasattr(self.backend,"search_preview") else None
        if not value:
            return {"image":None}
        try:
            age=(self._clock_ns()-value["stamp_ns"])/1e9
            if (value.get("map_id")!=self.active_map_id or value.get("epoch")!=self.scan_epoch()
                    or not 0<=age<=6):
                return {"image":None}
            return {**value,"age":age}
        except (ValueError,KeyError,TypeError):
            return {"image":None}

    def _clock_ns(self):
        return self.backend._now_ns() if hasattr(self.backend, "_now_ns") else time.time_ns()

    def _cancel_goal(self):
        if not self.search.cancel_observation():
            self.backend.cancel_goal()

    def _search_result(self, goal, callback, status, detail):
        if str(status).lower() in ("succeeded", "success"):
            self._idle_best_effort()
            if goal.get("search_run")==self.search.run_id and self.search.observe(callback, goal, self._clock_ns()):
                return
            callback("CANCELED", {"reason":"search_no_longer_running"})
            return
        callback(status, detail)

    def _search_finish(self, state, reason):
        self._idle_best_effort()
        if self.task.is_busy():
            self.task.stop()
        self.search.stop(state, reason)
        result=self.search.snapshot()
        from .maps import _atomic_json
        path=self.directory/"search_runs"/(result["run_id"]+".json")
        path.parent.mkdir(exist_ok=True)
        _atomic_json(path, result)
        if state in ("succeeded","partial") and hasattr(self.backend,"say_search"):
            if state=="succeeded":
                text="已找到全部指定物品，位置已分别报告。"
            else:
                missing=["%s%d件"%(t["name"],t["required"]-t["found"]) for t in result["targets"] if t["found"]<t["required"]]
                text="本轮搜索结束。还未找到"+ "、".join(missing)+"。"
            self.backend.say_search({"id":uuid.uuid4().hex,"run_id":result["run_id"],"text":text})
        self.event("search_finished", reason, result=result)

    def _search_tick(self):
        if not self.search.active():
            return
        task=self.task.snapshot()
        if task["state"]=="failed":
            self._search_finish("failed", str(task.get("error") or "导航失败"))
            return
        if self.search.state!="running":
            return
        health=self.health()
        if not health.get("vision_ready") and self.mode!="demo":
            self.search.pause()
            self._idle_best_effort()
            if task["state"]=="running":
                self.task.pause()
            self.event("search_health_pause","寻物视觉状态异常，已暂停",
                       detail=health.get("vision_status"))
            return
        batches=(self.backend.pop_object_detections()
                 if hasattr(self.backend,"pop_object_detections") else [])
        now=self._clock_ns()
        for batch in batches:
            for finding in self.search.ingest(batch, now):
                self.event("object_confirmed",finding["text"],run_id=self.search.run_id,finding=finding)
                if hasattr(self.backend,"say_search"):
                    self.backend.say_search({"run_id":self.search.run_id,**finding})
        if self.search.all_found():
            self._search_finish("succeeded","已找到全部指定物品")
            return
        if task["state"]=="succeeded":
            self._search_finish("partial","本轮观察路线已完成，请查看已找到和未找到目标")
            return
        self.search.tick_observation(now)

    def _prepare_search(self):
        with self.lock:
            self._editable()
            if not self.active_map_id:
                raise RequestError("请先选择当前地图",409)
            already = self.robot_mode=="navigation" and self.depth_navigation and self.processes.search_enabled
            running={p["name"] for p in self.processes.snapshot() if p["running"]}
            healthy=self.mode=="demo" or (self.health().get("vision_ready") and self.health().get("depth_ready"))
            if already and healthy and (self.mode=="demo" or {"search","depth"}<=running):
                return {"accepted":True,"robot_mode":"navigation","already_prepared":True}
            self.set_motion(False)
            self.depth_navigation=True
            self.processes.depth_enabled=True
            self.processes.search_enabled=True
        return self.change_mode("navigation")

    def _start_search(self, data):
        with self.lock:
            self._editable()
            self._motion_ready()
            if self.owner:
                raise RequestError("请先释放手动控制",409)
            if not self.depth_navigation or not self.processes.search_enabled:
                raise RequestError("请先点击准备寻物，自动启用相机和深度避障",409)
            if self.mode!="demo" and not self.health().get("vision_ready"):
                raise RequestError("视觉或语音尚未就绪，请查看寻物状态",409)
            map_id,points=self.selected_points(data)
            vision=self.health().get("vision_status") or {}
            fov=finite(vision.get("horizontal_fov_degrees") or 60.,"相机视野")
            inference=finite(vision.get("inference_seconds") or 2.,"推理耗时")
            if not 5<=fov<=179 or not 0<inference<=30:
                raise RequestError("相机视野或推理耗时无效",409)
            views=max(4,min(12,math.ceil(360./max(15.,fov*.75))))
            capture=max(2.,min(12.,3*max(1./3.,inference)*1.2))
            self.search.start(map_id,self.scan_epoch(),data.get("targets"),
                              self.store.rooms(map_id),self._clock_ns())
            goals=[]
            for point in points:
                for index in range(views):
                    offset=index*2*math.pi/views
                    goal={**point,"yaw":math.atan2(math.sin(point["yaw"]+offset),
                                                 math.cos(point["yaw"]+offset)),
                          "search_run":self.search.run_id,"capture_seconds":capture}
                    goals.append(goal)
            try:
                self.task.start(map_id,goals)
            except Exception:
                self.search.stop("failed","寻物路线启动失败")
                raise
            self.event("search_started","多目标寻物已开始",search=self.search.snapshot())
            return self.search.snapshot()

    def _send_goal(self, goal, callback):
        # Called with the task lock: never acquire the app lock here.
        with self.motion_lock:
            try:
                if self.robot_mode != "navigation" or goal.get("map_id") != self.active_map_id:
                    raise RequestError("任务地图或运行模式已变化", 409)
                self._motion_ready()
                self.backend.set_control_mode("nav")
                result_callback=callback
                if goal.get("search_run"):
                    if self.mode!="demo" and not self.health().get("vision_ready"):
                        raise RequestError("寻物视觉尚未就绪",409)
                    result_callback=lambda status,detail=None:self._search_result(goal,callback,status,detail)
                self.backend.send_goal(goal, result_callback)
            except Exception as exc:
                self._idle_best_effort()
                callback("REJECTED", {"message": str(exc)})

    def _idle_best_effort(self):
        try:
            self.backend.set_control_mode("idle")
        except Exception:
            # A failed executor cannot publish. The separate guard expires the
            # backend heartbeat; continue process cleanup instead of raising.
            pass

    def _monitor(self):
        while not self.closed.wait(0.05):
            try:
                with self.lock:
                    task = self.task.snapshot()
                    tick = time.monotonic()
                    if self.owner and tick - self.owner_updated > 1.0:
                        self.owner = self.owner_token = None
                    manual = bool(self.owner and tick - self.manual_updated <= 0.3)
                    if task["state"] == "running":
                        health = self.health()
                        if not health.get("localization_ready") or not health.get("guard_ready") or (health.get("depth_required") and not health.get("depth_ready")):
                            self._idle_best_effort()
                            self.search.pause()
                            self.task.pause()
                            self.event("task_health_pause", "定位、传感器或速度守护状态异常，任务已请求暂停")
                        # Never grant permission from a sampled task state.
                        # Only sending a new goal or a fresh manual request may
                        # grant it; pause/cancel cannot be undone by this loop.
                    elif not manual:
                        self.backend.set_control_mode("idle")
                    self._search_tick()
            except Exception as exc:
                self.mode_error = "控制监测异常：" + str(exc)
                self._idle_best_effort()

    def snapshot(self):
        with self.lock:
            health = self.health()
            task = self.task.snapshot()
            control = {"owner": self.owner, "teleop_active": bool(self.owner and time.monotonic() - self.manual_updated <= 0.3),
                       "stationary_feedback": self._stationary_feedback(health)}
            with self.event_lock:
                events = list(self.events)[-30:]
            return {"mode": self.mode, "robot_mode": self.robot_mode,
                    "motion_enabled": self.motion_enabled,
                    "depth_navigation": self.depth_navigation,
                    "search": self.search.snapshot(),
                    "search_rooms": self.store.rooms(self.active_map_id) if self.active_map_id else [],
                    "scan_epoch": "%s-%d" % (self.session_id, self.scan_epoch_counter),
                    "motion_control": self._motion_control_locked(health, task),
                    "manual_speed": manual_speed_profile(health, demo=self.mode == "demo", mapping=self.robot_mode == "mapping"),
                    "active_map_id": self.active_map_id,
                    "health": health, "pose": health.get("pose"), "path": health.get("path", []),
                    "task": task, "control": control, "events": events,
                    "processes": self.processes.snapshot(), "error": self.mode_error}

    def current_map(self):
        if self.robot_mode == "mapping":
            grid = self.backend.get_map()
            if grid:
                return {**grid, "map_id": None, "live": True}
        if self.active_map_id:
            return self.store.get_grid(self.active_map_id)
        return {"map": None}

    def _editable(self):
        if self.task.snapshot()["state"] in ("running", "canceling", "paused"):
            raise RequestError("任务尚未结束，请先停止任务再编辑地图或点位", 409)
        if self.search.active():
            raise RequestError("请先结束当前寻物任务",409)
        if self.robot_mode == "transition":
            raise RequestError("模式切换中，请稍后操作", 409)

    def change_mode(self, mode):
        if mode not in ("idle", "mapping", "navigation"):
            raise RequestError("未知工作模式")
        with self.lock:
            if self.closed.is_set():
                raise RequestError("操作台正在关闭", 409)
            self._editable()
            if mode == "navigation" and not self.active_map_id:
                raise RequestError("请先保存或选择地图", 409)
            raw = self.backend.snapshot()
            conflicts = raw.get("conflict_nodes", [])
            if self.mode == "ros" and mode != "idle" and not self.processes.snapshot():
                if not raw.get("discovery_ready"):
                    raise RequestError("正在检查已有ROS节点，请稍后重试", 409)
                if conflicts:
                    raise RequestError("检测到已有ROS驱动/建图/导航进程，请先结束原启动链：" + ", ".join(conflicts), 409)
            if raw.get("active_goal"):
                raise RequestError("导航动作仍在取消或结束，请等待确认后再切换模式", 409)
            selected_map = self.active_map_id
            self.robot_mode = "transition"
            self.scan_epoch_counter += 1
            self.mode_error = None
            self.owner = self.owner_token = None
            self.initial_pose_map_id = None
            self._idle_best_effort()

        def work():
            try:
                if self.closed.is_set():
                    return
                if hasattr(self.backend, "set_depth_required"):
                    self.backend.set_depth_required(self.depth_navigation and mode == "navigation")
                if hasattr(self.backend, "invalidate_localization"):
                    self.backend.invalidate_localization()
                path = self.store.map_yaml(selected_map) if mode == "navigation" else None
                self.processes.switch(mode, path)
                if hasattr(self.backend, "acknowledge_mode_restart"):
                    self.backend.acknowledge_mode_restart()
                if hasattr(self.backend, "set_robot_mode"):
                    self.backend.set_robot_mode(mode)
                with self.lock:
                    if not self.closed.is_set():
                        self.robot_mode = mode
                self.event("mode_changed", "工作模式已切换", robot_mode=mode)
            except Exception as exc:
                self._idle_best_effort()
                with self.lock:
                    self.robot_mode = "error"
                    self.mode_error = str(exc)
                self.event("mode_failed", str(exc))
        self.mode_thread = threading.Thread(target=work, daemon=True)
        self.mode_thread.start()
        return {"accepted": True, "robot_mode": "transition"}

    def selected_points(self, data):
        map_id = data.get("map_id")
        if map_id != self.active_map_id:
            raise RequestError("目标地图与当前地图不一致", 409)
        ids = data.get("waypoint_ids")
        if not isinstance(ids, list) or not ids or len(ids) > 100 or len(set(ids)) != len(ids):
            raise RequestError("请选择1到100个不重复的目标点")
        available = {point["id"]: point for point in self.store.waypoints(map_id)}
        try:
            return map_id, [available[point_id] for point_id in ids]
        except (KeyError, TypeError) as exc:
            raise RequestError("所选点位不存在或不属于当前地图") from exc

    def command(self, path, data):
        if not isinstance(data, dict):
            raise RequestError("请求必须为JSON对象")
        if path == "/api/search/prepare":
            return self._prepare_search()
        if path == "/api/search/start":
            return self._start_search(data)
        if path == "/api/rooms":
            with self.lock:
                self._editable()
                if data.get("map_id")!=self.active_map_id:
                    raise RequestError("区域地图与当前地图不一致",409)
                rooms=self.store.save_rooms(self.active_map_id,data.get("rooms"))
            self.event("rooms_saved","房间区域已保存",map_id=self.active_map_id)
            return {"rooms":rooms}
        if path == "/api/navigation-profile":
            enabled=data.get("depth_enabled")
            if type(enabled) is not bool:raise RequestError("depth_enabled必须是布尔值")
            with self.lock:
                self._editable()
                if self.robot_mode not in ("idle", "error") or self.owner or self.health().get("active_goal"):
                    raise RequestError("先停止任务并回到空闲，再切换深度避障",409)
                with self.motion_lock:
                    self.motion_enabled=False
                    self._idle_best_effort()
                    self.depth_navigation=enabled
                    self.processes.depth_enabled=enabled
            self.event("depth_profile_changed","深度避障模式已切换",enabled=enabled)
            return {"depth_navigation":enabled,"motion_enabled":False}
        if path == "/api/motion":
            return self.set_motion(data.get("enabled"))
        if path == "/api/mode":
            self.processes.search_enabled=False
            return self.change_mode(data.get("mode"))
        if path == "/api/maps/save":
            with self.lock:
                self._editable()
                if self.robot_mode != "mapping":
                    raise RequestError("请先进入建图模式", 409)
                grid = self.backend.get_map()
                if not grid:
                    raise RequestError("尚未收到地图，请等待建图数据", 409)
                result = self.store.save_grid(data.get("name", "新地图"), grid)
                self.active_map_id = result["id"]
                self.initial_pose_map_id = None
                self.scan_epoch_counter += 1
                self._save_selection()
            self.event("map_saved", "地图已另存为独立版本", map_id=result["id"])
            return result
        if path == "/api/maps/select":
            with self.lock:
                self._editable()
                if self.robot_mode not in ("idle", "error"):
                    raise RequestError("请先切回待机，再更换地图", 409)
                map_id = data.get("map_id")
                grid = self.store.get_grid(map_id)
                self.active_map_id = map_id
                self.initial_pose_map_id = None
                self.scan_epoch_counter += 1
                self._save_selection()
                if self.mode == "demo":
                    self.backend.select_grid(grid)
            self.event("map_selected", "已选择地图，需要重新确认初始定位", map_id=map_id)
            return {"map_id": map_id}
        if path == "/api/waypoints":
            with self.lock:
                self._editable()
                if data.get("map_id") != self.active_map_id:
                    raise RequestError("点位只能保存到当前地图", 409)
                if self.robot_mode == "mapping":
                    raise RequestError("请先保存地图并离开建图模式，再录入正式点位", 409)
                result = self.store.save_waypoint(self.active_map_id, data)
            self.event("waypoint_saved", "点位已保存，尚未发送运动目标", waypoint_id=result["id"])
            return result
        if path == "/api/initial-pose":
            with self.lock:
                if self.robot_mode != "navigation" or self.task.snapshot()["state"] in ("running", "canceling"):
                    raise RequestError("请在导航准备阶段设置初始定位", 409)
                pose = {key: finite(data.get(key), key) for key in ("x", "y", "yaw")}
                self.backend.set_initial_pose(pose)
                self.initial_pose_map_id = self.active_map_id
                self.scan_epoch_counter += 1
            self.event("initial_pose", "已提交初始位姿，等待定位状态就绪", pose=pose)
            return {"accepted": True}
        if path == "/api/tasks/preview":
            if self.robot_mode != "navigation" or not self.health().get("localization_ready"):
                raise RequestError("请先进入导航模式并完成初始定位", 409)
            map_id, points = self.selected_points(data)
            paths, issues, previous = [], [], None
            for point in points:
                try:
                    paths.append(self.backend.plan_path(previous, point))
                except Exception as exc:
                    issues.append({"waypoint_id": point["id"], "message": str(exc)})
                    break
                previous = point
            return {"map_id": map_id, "valid": not issues, "paths": paths, "issues": issues,
                    "message": "路径检查仅反映当前地图和代价地图，动态场景仍需执行时避障"}
        if path == "/api/tasks/start":
            with self.lock:
                if self.robot_mode != "navigation":
                    raise RequestError("请先进入导航模式", 409)
                self._motion_ready()
                if self.owner:
                    raise RequestError("请先释放手动控制", 409)
                map_id, points = self.selected_points(data)
                return self.task.start(map_id, points)
        if path == "/api/tasks/pause":
            with self.lock:
                self._idle_best_effort()
                self.search.pause()
                return self.task.pause()
        if path == "/api/tasks/resume":
            with self.lock:
                self._motion_ready()
                if self.owner:
                    raise RequestError("请先释放手动控制", 409)
                self.search.resume()
                return self.task.resume()
        if path == "/api/tasks/stop":
            with self.lock:
                self.owner = self.owner_token = None
                self._idle_best_effort()
                result = self.task.stop()
                self.search.stop(reason="用户停止任务")
            self.event("task_stopped", "已撤销任务和手动控制，速度守护将保持停车")
            return result
        if path == "/api/control/claim":
            with self.lock:
                self._motion_ready(navigation=False)
                if self.robot_mode not in ("mapping", "navigation"):
                    raise RequestError("请先进入建图或导航模式", 409)
                if self.task.snapshot()["state"] in ("running", "canceling"):
                    raise RequestError("请先暂停或停止自主任务，再接管遥控", 409)
                if self.owner and time.monotonic() - self.owner_updated <= 1.0:
                    raise RequestError("另一个操作端正在控制小车", 409)
                self.owner, self.owner_token = uuid.uuid4().hex, secrets.token_urlsafe(24)
                self.owner_updated = time.monotonic()
                return {"client_id": self.owner, "lease_token": self.owner_token}
        if path in ("/api/teleop", "/api/control/release"):
            with self.lock:
                if data.get("client_id") != self.owner or not self.owner_token or not secrets.compare_digest(str(data.get("lease_token", "")), self.owner_token):
                    raise RequestError("手动控制租约无效，请重新按住操作", 409)
                if path.endswith("release"):
                    self.owner = self.owner_token = None
                    self.backend.set_control_mode("idle")
                    return {"released": True}
                health = self._motion_ready(navigation=False)
                if self.robot_mode not in ("mapping", "navigation") or self.task.snapshot()["state"] in ("running", "canceling"):
                    raise RequestError("当前状态不允许手动遥控", 409)
                values = [finite(data.get(key, 0), key) for key in ("x", "y", "yaw")]
                profile = manual_speed_profile(health, demo=self.mode == "demo", mapping=self.robot_mode == "mapping")
                if any(values):
                    if not profile["available"]:
                        self._idle_best_effort()
                        raise RequestError(profile["reason"], 409)
                    if any(abs(value) > profile["limits"][axis] for axis, value in zip(("x", "y", "yaw"), values)):
                        self._idle_best_effort()
                        raise RequestError("遥控速度超过当前守护或操作台上限")
                self.owner_updated = self.manual_updated = time.monotonic()
                self.backend.set_control_mode("manual")
                self.backend.teleop(*values)
                return {"accepted": True}
        raise RequestError("接口不存在", 404)

    def delete_waypoint(self, map_id, point_id):
        with self.lock:
            self._editable()
            if map_id != self.active_map_id:
                raise RequestError("点位不属于当前地图", 409)
            self.store.delete_waypoint(map_id, point_id)
        return {"deleted": True}

    def close(self):
        self.closed.set()
        with self.motion_lock:
            self.motion_enabled = False
            self._idle_best_effort()
        errors = []
        try:
            self.task.stop()
        except Exception as exc:
            errors.append("取消任务：" + str(exc))
        self.monitor.join(timeout=2)
        if self.mode_thread and self.mode_thread is not threading.current_thread():
            self.mode_thread.join(timeout=15)
        try:
            self.processes.close()
        except Exception as exc:
            errors.append("回收启动组：" + str(exc))
        finally:
            try:
                self.backend.close()
            except Exception as exc:
                errors.append("关闭ROS接入：" + str(exc))
        if errors:
            self.event("shutdown_error", "; ".join(errors))

    def export_logs(self):
        with self.event_lock:
            # Limit one export to the most recent 10 MiB, including prior runs.
            with self.log_path.open("rb") as stream:
                stream.seek(0, 2)
                size = stream.tell()
                offset = max(0, size - 10 * 1024 * 1024)
                stream.seek(offset)
                if offset:
                    stream.readline()
                records = [json.loads(line) for line in stream if line.strip()]
        return {"events": records, "truncated": bool(offset), "mode": self.mode,
                "exported_at": datetime.now(timezone.utc).isoformat()}


class ConsoleHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, app):
        self.app = app
        super().__init__(address, ConsoleHandler)


class ConsoleHandler(BaseHTTPRequestHandler):
    server_version = "RoboCupConsole/0.5.1"

    def log_message(self, format, *args):
        # Never log query strings, authentication headers, or request bodies.
        pass

    def respond(self, value, status=200, content_type="application/json; charset=utf-8"):
        body = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def local_access_allowed(self):
        # Only opt-in, direct loopback connections with a loopback Host qualify.
        # Forwarded/X-Forwarded-* headers never establish local trust.
        if not self.server.app.allow_local_access:
            return False
        try:
            hosts = self.headers.get_all("Host", [])
            if len(hosts) != 1 or not hosts[0] or any(character.isspace() for character in hosts[0]):
                return False
            host = urlsplit("//" + hosts[0])
            if host.username is not None or host.password is not None or host.path or host.query or host.fragment:
                return False
            if (host.port if host.port is not None else 80) != self.server.server_port:
                return False
            if not ipaddress.ip_address(self.client_address[0]).is_loopback:
                return False
            return host.hostname == "localhost" or ipaddress.ip_address(host.hostname).is_loopback
        except (ValueError, TypeError):
            return False

    def access_allowed(self):
        key = self.server.app.access_key
        return not key or self.local_access_allowed() or secrets.compare_digest(self.headers.get("X-RoboCup-Access-Key", ""), key)

    def mutation_allowed(self):
        if not self.access_allowed():
            return False
        token = self.headers.get("X-RoboCup-Token", "")
        origin = self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            return False
        return secrets.compare_digest(token, self.server.app.token)

    def do_GET(self):
        try:
            url = urlsplit(self.path)
            if url.path in ("/", "/index.html", "/app.js", "/keyboard.js", "/speed.js", "/scan.js", "/style.css"):
                filename = {"/": "index.html", "/index.html": "index.html", "/app.js": "app.js", "/keyboard.js": "keyboard.js", "/speed.js": "speed.js", "/scan.js": "scan.js", "/style.css": "style.css"}[url.path]
                content_type = {"index.html": "text/html; charset=utf-8", "app.js": "text/javascript; charset=utf-8", "keyboard.js": "text/javascript; charset=utf-8", "speed.js": "text/javascript; charset=utf-8", "scan.js": "text/javascript; charset=utf-8", "style.css": "text/css; charset=utf-8"}[filename]
                self.respond((package_root() / "web" / filename).read_bytes(), content_type=content_type)
                return
            if not self.access_allowed():
                self.respond({"error": "需要访问口令", "requires_access_key": True}, 401)
                return
            app = self.server.app
            if url.path == "/api/session":
                value = {"token": app.token}
            elif url.path == "/api/state":
                value = app.snapshot()
            elif url.path == "/api/maps":
                value = {"maps": app.store.list_maps()}
            elif url.path == "/api/map":
                value = app.current_map()
            elif url.path == "/api/scan":
                value = app.scan()
            elif url.path == "/api/search/frame":
                value = app.search_frame()
            elif url.path == "/api/logs":
                value = app.export_logs()
            elif url.path == "/api/waypoints":
                map_id = parse_qs(url.query).get("map_id", [app.active_map_id])[0]
                value = {"waypoints": app.store.waypoints(map_id) if map_id else []}
            else:
                raise RequestError("接口不存在", 404)
            self.respond(value)
        except (ValueError, OSError, KeyError) as exc:
            self.respond({"error": str(exc)}, getattr(exc, "status", 400))
        except Exception:
            self.respond({"error": "服务内部错误，请查看车端日志"}, 500)

    def _mutation(self, delete=False):
        try:
            if not self.mutation_allowed():
                self.respond({"error": "访问口令、会话或来源校验失败"}, 403)
                return
            app = self.server.app
            url = urlsplit(self.path)
            if delete:
                prefix = "/api/waypoints/"
                if not url.path.startswith(prefix):
                    raise RequestError("接口不存在", 404)
                map_id = parse_qs(url.query).get("map_id", [None])[0]
                result = app.delete_waypoint(map_id, unquote(url.path[len(prefix):]))
            else:
                length = int(self.headers.get("Content-Length", "0"))
                if length < 0 or length > 1024 * 1024:
                    raise RequestError("请求体过大", 413)
                raw = self.rfile.read(length)
                result = app.command(url.path, json.loads(raw or b"{}"))
            self.respond(result)
        except (ValueError, OSError, KeyError, TypeError) as exc:
            self.respond({"error": str(exc)}, getattr(exc, "status", 400))
        except Exception as exc:
            self.server.app.event("request_error", type(exc).__name__)
            self.respond({"error": "操作失败，请查看车端状态与日志"}, 500)

    def do_POST(self):
        self._mutation()

    def do_DELETE(self):
        self._mutation(delete=True)


def main():
    parser = argparse.ArgumentParser(description="RoboCup 本地导航操作台")
    parser.add_argument("--mode", choices=("demo", "ros"), default="demo")
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--data-dir", default=str(Path.cwd() / ".runtime" / "navigation"))
    parser.add_argument("--import-map", action="append", default=[], help="从现有YAML+PGM导入独立地图版本，可重复")
    parser.add_argument("--allow-local-access", action="store_true", help="直接回环地址连接免访问口令；仍校验会话及来源")
    parser.add_argument("--depth-navigation", action=argparse.BooleanOptionalAction, default=True, help="导航自动启用深度避障，启动时运动关闭")
    parser.add_argument("--allow-motion", action="store_true", help="兼容启动时启用运动；默认关闭，可在控制台中显式启用")
    args = parser.parse_args()
    access_key = os.environ.get("ROBOCUP_CONSOLE_ACCESS_KEY")
    if args.bind not in ("127.0.0.1", "localhost", "::1") and not access_key:
        parser.error("局域网监听必须通过ROBOCUP_CONSOLE_ACCESS_KEY设置访问口令")
    app = ConsoleApp(args.data_dir, args.mode, args.allow_motion, access_key, allow_local_access=args.allow_local_access, depth_navigation=args.depth_navigation)
    for source in args.import_map:
        imported = app.store.import_yaml(Path(source))
        app.active_map_id = imported["id"]
        app.initial_pose_map_id = None
        app.scan_epoch_counter += 1
        app._save_selection()
        if args.mode == "demo":
            app.backend.select_grid(app.store.get_grid(imported["id"]))
        app.event("map_imported", "已从现有地图导入新版本", map_id=imported["id"])
    server = ConsoleHTTPServer((args.bind, args.port), app)
    stopping = threading.Event()

    def stop(signum=None, frame=None):
        if not stopping.is_set():
            stopping.set()
            threading.Thread(target=server.shutdown, daemon=True).start()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    print(f"RoboCup navigation console: http://{args.bind}:{args.port} ({args.mode})", flush=True)
    if args.mode == "demo":
        print("离线演示：地图、机器人和任务反馈均为模拟，不连接小车。", flush=True)
    elif not args.allow_motion:
        print("ROS接入已启动，运动默认关闭。", flush=True)
    try:
        server.serve_forever(poll_interval=0.2)
    finally:
        server.server_close()
        app.close()


if __name__ == "__main__":
    main()
