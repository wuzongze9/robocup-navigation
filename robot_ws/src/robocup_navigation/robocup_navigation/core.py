"""A finite navigation task queue, independent of ROS and HTTP.

``send_goal(goal, callback)`` must return promptly. Its callback can run inline
or on another thread and reports a terminal status plus a detail dictionary.
``cancel_goal()`` requests cancellation; the original callback acknowledges it.
Pausing never advances to another goal until the user resumes the task.
"""

from __future__ import annotations

from copy import deepcopy
import threading
from typing import Callable
from uuid import uuid4


class TaskEngine:
    """Execute an immutable copy of a waypoint sequence exactly once.

    ``index`` is the zero-based active/next waypoint index. ``completed`` is a
    list of result records, each with index, goal, status and backend detail.
    A paused task is still busy and must be resumed or stopped before restart.
    """

    _BUSY = frozenset({"running", "canceling", "paused"})

    def __init__(
        self,
        send_goal: Callable,
        cancel_goal: Callable,
        event_callback: Callable | None = None,
    ):
        self._send_goal = send_goal
        self._cancel_goal = cancel_goal
        self._event_callback = event_callback
        self._lock = threading.RLock()
        self._generation = 0
        self._token = None
        self._dispatching = False
        self._dispatch_requested = False
        self._state = "idle"
        self._index = 0
        self._waypoints = []
        self._completed = []
        self._error = None
        self._run_id = None
        self._map_id = None
        self._current_goal = None

    def _snapshot_locked(self):
        return deepcopy({
            "state": self._state,
            "index": self._index,
            "total": len(self._waypoints),
            "current_goal": self._current_goal,
            "waypoints": self._waypoints,
            "completed": self._completed,
            "error": self._error,
            "run_id": self._run_id,
            "map_id": self._map_id,
        })

    def snapshot(self):
        with self._lock:
            return self._snapshot_locked()

    def is_busy(self):
        with self._lock:
            return self._state in self._BUSY

    def _emit_locked(self):
        if self._event_callback is not None:
            # An observer must not interrupt cancellation or queue ownership.
            try:
                self._event_callback(self._snapshot_locked())
            except Exception:
                pass

    def start(self, map_id, waypoints):
        with self._lock:
            if self._state in self._BUSY:
                raise RuntimeError("A task is already active; resume or stop it first")
            if not isinstance(map_id, str) or not map_id:
                raise ValueError("A map_id is required")
            if not isinstance(waypoints, (list, tuple)) or not waypoints:
                raise ValueError("At least one waypoint is required")
            queue = deepcopy(list(waypoints))
            if not all(isinstance(goal, dict) for goal in queue):
                raise ValueError("Each waypoint must be a dictionary")
            for goal in queue:
                if goal.get("map_id", map_id) != map_id:
                    raise ValueError("Every waypoint must belong to the selected map")
                if goal.get("frame_id", "map") != "map":
                    raise ValueError("Navigation waypoints must use the map frame")
            self._generation += 1
            self._token = None
            self._run_id = uuid4().hex
            self._map_id = map_id
            self._waypoints = queue
            self._completed = []
            self._index = 0
            self._error = None
            self._state = "running"
            self._current_goal = None
            self._emit_locked()
            self._pump_locked()
            return self._snapshot_locked()

    def _pump_locked(self):
        # The small trampoline avoids recursion when a demo/backend reports
        # success synchronously for hundreds of consecutive waypoints.
        self._dispatch_requested = True
        if self._dispatching:
            return
        self._dispatching = True
        try:
            while self._dispatch_requested:
                self._dispatch_requested = False
                if self._state != "running" or self._token is not None:
                    continue
                if self._index >= len(self._waypoints):
                    self._state = "succeeded"
                    self._current_goal = None
                    self._emit_locked()
                    continue
                generation = self._generation
                token = uuid4().hex
                self._token = token
                self._current_goal = deepcopy(self._waypoints[self._index])
                goal = deepcopy(self._current_goal)
                self._emit_locked()

                def result(status, detail=None, *, _g=generation, _t=token):
                    self._on_result(_g, _t, status, detail)

                try:
                    # Holding the RLock makes checking ownership and submitting
                    # indivisible with respect to pause/stop. Inline callbacks
                    # can re-enter it; backend calls must never wait on a callback.
                    self._send_goal(goal, result)
                except Exception as exc:
                    if self._generation == generation and self._token == token:
                        self._on_result(generation, token, "failed", {
                            "message": str(exc), "source": "send_goal",
                        })
        finally:
            self._dispatching = False

    def _on_result(self, generation, token, status, detail):
        with self._lock:
            if generation != self._generation or token != self._token:
                return
            if self._state not in {"running", "canceling"}:
                return
            detail = deepcopy(detail if isinstance(detail, dict) else {
                "message": "" if detail is None else str(detail),
            })
            normalized = str(status).strip().lower()
            pause_pending = self._state == "canceling"
            self._token = None
            if normalized in {"succeeded", "success"}:
                self._completed.append({
                    "index": self._index,
                    "goal": deepcopy(self._current_goal),
                    "status": "succeeded",
                    "detail": detail,
                })
                self._index += 1
                self._current_goal = None
                if pause_pending:
                    # A success that races with pause is credited, but it does
                    # not permit dispatching the following waypoint.
                    self._state = "paused"
                    self._emit_locked()
                else:
                    self._emit_locked()
                    self._pump_locked()
                return
            if normalized in {"canceled", "cancelled"} and pause_pending:
                self._state = "paused"
                self._current_goal = None
                self._emit_locked()
                return
            self._state = "failed"
            self._error = {
                "status": normalized or "unknown",
                "message": detail.get("message") or detail.get("reason") or "Goal did not succeed",
                "detail": detail,
            }
            self._emit_locked()

    def pause(self):
        with self._lock:
            if self._state in {"paused", "canceling"}:
                return self._snapshot_locked()
            if self._state != "running":
                raise RuntimeError("Only a running task can be paused")
            self._state = "canceling"
            self._emit_locked()
            try:
                self._cancel_goal()
            except Exception as exc:
                self._token = None
                self._state = "failed"
                self._error = {
                    "status": "cancel_error", "message": str(exc),
                    "detail": {"source": "cancel_goal"},
                }
                self._emit_locked()
            return self._snapshot_locked()

    def resume(self):
        with self._lock:
            if self._state != "paused":
                raise RuntimeError("Wait for the task to pause before resuming")
            self._state = "running"
            self._error = None
            self._emit_locked()
            self._pump_locked()
            return self._snapshot_locked()

    def stop(self):
        with self._lock:
            active_goal = self._token is not None
            # Invalidate before cancellation, because it may callback inline.
            self._generation += 1
            self._token = None
            self._state = "stopped"
            self._waypoints = []
            self._current_goal = None
            self._index = 0
            self._error = None
            self._dispatch_requested = False
            self._emit_locked()
            if active_goal:
                try:
                    self._cancel_goal()
                except Exception as exc:
                    self._error = {
                        "status": "cancel_error", "message": str(exc),
                        "detail": {"source": "cancel_goal"},
                    }
                    self._emit_locked()
            return self._snapshot_locked()
