"""ROS 2 Humble adapter for the operator console.

Importing this module does not initialize ROS or start robot hardware. Windows
can import it for offline use; ``start`` reports missing ROS dependencies.
"""

from __future__ import annotations

from array import array
from collections import deque
import copy
from dataclasses import dataclass, field
import hashlib
import json
import logging
import math
from pathlib import Path
import threading
import time
import uuid

try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.context import Context
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32, String
    from std_srvs.srv import Empty
    from tf2_ros import Buffer, TransformListener
except ImportError as import_error:
    _ROS_ERROR = str(import_error)
    _ROS_AVAILABLE = False
    # Keep the names defined so offline imports can still reach the pure
    # display helpers; start() is what reports the missing dependency.
    Time = Duration = None
else:
    _ROS_ERROR = None
    _ROS_AVAILABLE = True

from .scan_view import (SCAN_MAX_AGE, is_stationary, rounded, scan_points,
                        transform)
from .teleop_policy import GUARD_STATUS_MAX_AGE


class RosUnavailableError(RuntimeError):
    """The live backend requires a sourced ROS 2 Humble installation."""


# Index by the raw octet of a ROS int8. Keep the original digest encoding
# (unknown=-1 -> 0, occupancy 0..100 -> 1..101). Each unused octet maps
# to a sentinel outside that encoding.
_MAP_DIGEST_TABLE = bytes(range(1, 102)) + bytes([255]) * 154 + bytes([0])


def _map_digest_cells(cells):
    if isinstance(cells, array) and cells.typecode == 'b':
        encoded = cells.tobytes().translate(_MAP_DIGEST_TABLE)
        return None if b'\xff' in encoded else encoded
    # Non-ROS adapters and tests may supply ordinary sequences.
    if any(value < -1 or value > 100 for value in cells):
        return None
    return bytes(value + 1 for value in cells)


def _yaw(quaternion):
    return math.atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))


def _number(value, label):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(label + ' must be finite')
    return result


@dataclass
class _PendingGoal:
    request: dict
    callback: object
    key: str = field(default_factory=lambda: uuid.uuid4().hex)
    handle: object = None
    cancel_requested: bool = False
    cancel_sent: bool = False
    cancel_at: float = None
    done: threading.Event = field(default_factory=threading.Event)


class RosBackend:
    """One process-local ROS bridge, with explicit motion permission.

    Goal callbacks receive SUCCEEDED, CANCELED, ABORTED or REJECTED. Transport
    failures are reported as ERROR, never as a fictitious ROS terminal state.
    Cancellation is complete only after the goal's result future completes.
    """

    MANUAL_LEASE = 0.30
    SCAN_MAX_AGE = 1.0
    ODOM_MAX_AGE = 1.0
    TF_MAX_AGE = 1.0
    GUARD_MAX_AGE = GUARD_STATUS_MAX_AGE
    CANCEL_TIMEOUT = 3.0
    INITIAL_REFRESH_ATTEMPTS = 3
    INITIAL_REFRESH_DELAY = 0.25
    INITIAL_REFRESH_INTERVAL = 0.5
    INITIAL_REFRESH_TIMEOUT = 4.0

    def __init__(self, data_dir):
        self.data_dir = Path(data_dir)
        self._lock = threading.RLock()
        self._context = None
        self._node = None
        self._executor = None
        self._thread = None
        self._started = False
        self._closing = False
        self._runtime_error = None
        self._mode = 'idle'
        self._manual_at = None
        self._map = None
        self._map_key = None
        self._map_stamp = None
        self._map_received = None
        self._pose_stamp = None
        self._initial_pose_map_key = None
        self._initial_pose_stamp_ns = None
        self._reset_initial_refresh()
        self._pose = None
        self._tf_age = None
        self._tf_error = None
        self._scan_received = None
        self._scan_stamp = None
        self._scan = None
        self._odom_received = None
        self._odom_stamp = None
        self._odom_velocity = None
        self._depth_required = False
        self._depth_status = None
        self._depth_received = None
        self._search_preview = None
        self._vision_status = None
        self._vision_received = None
        self._object_detections = deque(maxlen=100)
        self._guard_received = None
        self._guard = None
        self._amcl_seen = False
        self._amcl_covariance = None
        self._voltage = None
        self._voltage_received = None
        self._active = None
        self._cancel_unconfirmed = False
        self._cancel_fault_reason = None
        self._feedback = {}
        self._callback_threads = set()
        self._planning_lock = threading.Lock()
        self._started_at = None
        self._discovery_at = None
        self._discovery_error = None
        self._conflict_nodes = []

    def start(self):
        if not _ROS_AVAILABLE:
            raise RosUnavailableError('ROS 2 Humble Python dependencies are unavailable: '
                                      + str(_ROS_ERROR) + '. Use the offline backend on Windows.')
        with self._lock:
            if self._runtime_error:
                raise RuntimeError('Create a new backend after an executor failure: ' + self._runtime_error)
            if self._started:
                return
            if self._closing:
                raise RuntimeError('This backend has been closed; create a new instance.')
            context = Context()
            rclpy.init(args=[], context=context)
            self._context = context
            try:
                self._node = _BackendNode(self, context)
                # ROS callbacks are nonblocking. Serial dispatch avoids thread-pool
                # contention with the Python map/scan callbacks and TF listener.
                self._executor = SingleThreadedExecutor(context=context)
                self._executor.add_node(self._node)
                self._started = True
                self._started_at = time.monotonic()
                self._thread = threading.Thread(target=self._spin,
                                                name='robocup-ros-executor', daemon=True)
                self._thread.start()
            except Exception:
                if self._node is not None:
                    self._node.destroy_node()
                context.try_shutdown()
                self._node = None
                self._started = False
                raise

    def _spin(self):
        try:
            self._executor.spin()
        except Exception as error:
            with self._lock:
                self._runtime_error = str(error)
                self._mode = 'idle'

    def close(self):
        with self._lock:
            if self._closing:
                return
            self._closing = True
            node = self._node
            active = self._active
        if node is None:
            return
        # The guard drops permission immediately; cancellation still needs its
        # real action result. Do not invent a CANCELED result on local shutdown.
        self.cancel_goal()
        if active is not None and threading.current_thread() is not self._thread:
            active.done.wait(timeout=2.0)
        with self._lock:
            self._mode = 'idle'
            node.publish_mode('idle')
            node.publish_manual(0.0, 0.0, 0.0)
            self._started = False
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2.0)
        if self._thread is not None and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2.0)
        node.destroy_node()
        if self._context is not None:
            self._context.try_shutdown()
        with self._lock:
            self._node = None

    def _require_running(self):
        if not self._started or self._node is None or self._closing:
            raise RuntimeError('The ROS backend is not running.')
        if self._runtime_error:
            raise RuntimeError('The ROS executor failed: ' + self._runtime_error)

    @staticmethod
    def _stamp_ns(message):
        return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec

    def _age(self, received, stamp=None):
        if received is None:
            return None
        elapsed = max(0.0, time.monotonic() - received)
        if stamp and self._node is not None:
            stamp_age = (self._node.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp_age < -2.0:
                return None
            elapsed = max(elapsed, stamp_age)
        return elapsed

    def snapshot(self):
        with self._lock:
            connected = bool(self._started and self._thread is not None
                             and self._thread.is_alive() and not self._runtime_error)
            scan_age = self._age(self._scan_received, self._scan_stamp)
            odom_age = self._age(self._odom_received, self._odom_stamp)
            guard_age = self._age(self._guard_received)
            guard_ready = bool(guard_age is not None and guard_age <= self.GUARD_MAX_AGE
                               and self._guard and self._guard.get('ready') is True)
            map_ready = bool(self._map and self._map['frame_id'] == 'map')
            tf_ready = bool(self._tf_age is not None and self._tf_age <= self.TF_MAX_AGE)
            localization_ready = bool(connected and map_ready and self._amcl_seen
                                      and not self._cancel_unconfirmed
                                      and self._initial_pose_map_key == self._map_key
                                      and self._initial_pose_map_key is not None
                                      and self._pose is not None and tf_ready
                                      and scan_age is not None and scan_age <= self.SCAN_MAX_AGE
                                      and odom_age is not None and odom_age <= self.ODOM_MAX_AGE)
            return {
                'connected': connected, 'localization_ready': localization_ready,
                'pose': copy.deepcopy(self._pose), 'map_ready': map_ready,
                'scan_age': scan_age, 'tf_age': self._tf_age, 'odom_age': odom_age,
                'odom_velocity': copy.deepcopy(self._odom_velocity),
                'guard_ready': guard_ready, 'guard_age': guard_age,
                'vision_ready': bool(self._vision_status and self._vision_status.get('ready') is True and self._age(self._vision_received) is not None and self._age(self._vision_received)<.6),
                'vision_status': copy.deepcopy(self._vision_status),
                'depth_ready': bool(self._depth_status and self._depth_status.get('ready') is True and self._depth_status.get('calibration_verified') is True and self._depth_received is not None and time.monotonic()-self._depth_received <= .5),
                'depth_status': copy.deepcopy(self._depth_status),
                'guard': copy.deepcopy(self._guard),
                'voltage': self._voltage if self._age(self._voltage_received) is not None
                and self._age(self._voltage_received) < 10.0 else None,
                'feedback': copy.deepcopy(self._feedback), 'control_mode': self._mode,
                'active_goal': self._active is not None,
                'cancel_unconfirmed': self._cancel_unconfirmed,
                'fault': ({'code': 'cancel_unconfirmed', 'message': self._cancel_fault_reason,
                           'requires_mode_restart': True} if self._cancel_unconfirmed else None),
                'action_ready': bool(connected and self._node.navigator.server_is_ready()),
                'amcl_seen': self._amcl_seen,
                'map_key': self._map_key,
                'map_stamp': self._map_stamp,
                'map_age': self._age(self._map_received),
                'pose_stamp': self._pose_stamp,
                'initial_pose_submitted': bool(self._map_key is not None
                                              and self._initial_pose_map_key == self._map_key),
                'amcl_covariance': copy.deepcopy(self._amcl_covariance),
                'initial_pose_refresh': {'pending': self._initial_refresh_due is not None,
                                         'attempts': self._initial_refresh_attempts,
                                         'error': self._initial_refresh_error},
                'health_detail': {'executor_error': self._runtime_error, 'tf_error': self._tf_error},
                'conflict_nodes': list(self._conflict_nodes),
                'discovery_ready': bool(connected and self._started_at is not None
                                        and time.monotonic() - self._started_at >= 1.0
                                        and self._discovery_at is not None
                                        and time.monotonic() - self._discovery_at < 1.0
                                        and self._discovery_error is None),
            }

    def search_preview(self):
        with self._lock:
            return dict(self._search_preview) if self._search_preview else None

    def pop_object_detections(self):
        with self._lock:
            rows = list(self._object_detections)
            self._object_detections.clear()
        return rows

    def say_search(self, item):
        self._require_running()
        message = String()
        message.data = json.dumps(item, ensure_ascii=False, allow_nan=False)
        self._node._safe_publish(self._node.search_speech, message)

    def get_map(self):
        # on_map publishes a new grid; it never mutates a published grid.
        # Keep sensor/guard updates independent of a large HTTP map snapshot.
        with self._lock:
            grid = self._map
        if grid is None:
            return None
        return {**grid, 'origin': dict(grid['origin']), 'data': list(grid['data'])}

    def _now_ns(self):
        if self._node is not None:
            try:
                return int(self._node.get_clock().now().nanoseconds)
            except Exception:
                pass
        return time.time_ns()

    def _fresh_stationary(self):
        """Fresh, near-zero odometry feedback; never a motion permission."""
        with self._lock:
            velocity = self._odom_velocity
            received = self._odom_received
        if velocity is None or received is None:
            return False
        if time.monotonic() - received > self.ODOM_MAX_AGE:
            return False
        return is_stationary(velocity)

    def _lookup_transform_at(self, target, source, stamp_ns):
        """Look up TF at the scan's own time; never fall back to 'latest'."""
        buffer = getattr(self._node, 'tf_buffer', None)
        if buffer is None:
            raise RuntimeError('TF 缓冲区不可用')
        moment = Time(nanoseconds=int(stamp_ns)) if Time is not None else int(stamp_ns)
        if Duration is None:
            return buffer.lookup_transform(target, source, moment)
        return buffer.lookup_transform(target, source, moment,
                                       timeout=Duration(seconds=0.10))

    @staticmethod
    def _transform_values(transform_stamped):
        translation = transform_stamped.transform.translation
        rotation = transform_stamped.transform.rotation
        x, y, yaw = float(translation.x), float(translation.y), _yaw(rotation)
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            raise ValueError('TF 变换包含非有限数值')
        return x, y, yaw

    def scan_snapshot(self, map_id=None, mode='idle', epoch=''):
        """One laser frame for display; this never grants motion permission.

        ``map_points`` is the live localisation estimate (map <- laser at the
        scan instant).  ``base_points`` is preview material only: the browser
        applies the operator's draft pose itself, so dragging never publishes.
        """
        with self._lock:
            running = bool(self._started and self._node is not None
                           and not self._closing and not self._runtime_error)
            scan = dict(self._scan) if self._scan else None
            map_key = self._map_key
        result = {'epoch': epoch, 'map_id': map_id, 'mode': mode,
                  'scan_frame': None, 'scan_stamp': None, 'age': None,
                  'stationary': self._fresh_stationary(),
                  'map_tf_ok': False, 'base_tf_ok': False,
                  'map_points': [], 'base_points': [], 'map_key': map_key,
                  'max_age': SCAN_MAX_AGE, 'reason': ''}
        if not running:
            result['reason'] = 'ROS 接入未运行，无法读取激光。'
            return result
        if scan is None:
            result['reason'] = '尚未收到激光数据。'
            return result
        frame = scan.get('frame_id') or ''
        stamp_ns = int(scan.get('stamp_ns') or 0)
        if not frame:
            result['reason'] = '激光消息未给出坐标系（header.frame_id 为空）。'
            return result
        if stamp_ns <= 0:
            result['reason'] = '激光消息时间戳为零或缺失，无法按扫描时间查询 TF。'
            return result
        age = (self._now_ns() - stamp_ns) / 1e9
        if age < -2.0:
            result['reason'] = '激光时间戳与系统时间不一致，请先核对时钟。'
            return result
        age = max(0.0, age)
        result['scan_frame'] = frame
        result['scan_stamp'] = stamp_ns / 1e9
        result['age'] = age
        if age > SCAN_MAX_AGE:
            result['reason'] = '激光数据已过期（%.2f 秒未更新）。' % age
            return result
        points = scan.get('points') or []
        failures = {}
        for key, target in (('map', 'map'), ('base', 'base_footprint')):
            try:
                values = self._transform_values(self._lookup_transform_at(target, frame, stamp_ns))
                result[key + '_points'] = rounded(transform(points, *values))
                result[key + '_tf_ok'] = True
            except Exception as error:
                failures[key] = str(error) or type(error).__name__
        if not result['map_tf_ok'] and not result['base_tf_ok']:
            result['reason'] = ('无法按扫描时间查询 %s 到 map / base_footprint 的 TF：%s'
                                % (frame, '；'.join('%s: %s' % item for item in failures.items())))
        elif not result['map_tf_ok']:
            result['reason'] = '地图 TF 不可用（%s）；仅能预览初始位姿。' % failures.get('map', '')
        elif not result['base_tf_ok']:
            result['reason'] = '底盘 TF 不可用（%s）；无法预览初始位姿。' % failures.get('base', '')
        elif not result['stationary']:
            result['reason'] = '里程计未给出新鲜的归零反馈；实时激光仅供参考。'
        return result

    def invalidate_localization(self):
        """Clear retained map/pose readiness before a managed mode/map switch."""
        with self._lock:
            if self._active is not None:
                raise RuntimeError('Wait for the active goal to finish cancelling before switching maps.')
            self._mode = 'idle'
            if self._node is not None:
                self._node.publish_mode('idle')
            self._map = None
            self._map_key = None
            self._map_stamp = None
            self._map_received = None
            self._pose = None
            self._pose_stamp = None
            self._tf_age = None
            self._amcl_seen = False
            self._amcl_covariance = None
            self._initial_pose_map_key = None
            self._initial_pose_stamp_ns = None
            self._reset_initial_refresh()

    def acknowledge_mode_restart(self):
        """Clear an unknown-cancellation fault after a managed stack restart.

        The application must call this only after it has verified that its old
        mode process group is completely gone and the requested mode switch
        succeeded. Clearing a map/TF cache alone must never clear this latch.
        This does not certify hardware braking or physical standstill.
        """
        with self._lock:
            self._require_running()
            if self._active is not None or self._mode != 'idle':
                raise RuntimeError('A mode restart can be acknowledged only while idle with no active goal.')
            self._cancel_unconfirmed = False
            self._cancel_fault_reason = None

    def set_depth_required(self, required):
        with self._lock:
            self._depth_required = bool(required)

    def set_control_mode(self, mode):
        if mode not in ('idle', 'nav', 'manual'):
            raise ValueError('Unknown control mode: ' + str(mode))
        with self._lock:
            self._require_running()
            if mode != 'idle' and self._cancel_unconfirmed:
                raise RuntimeError('Navigation cancellation was not confirmed; restart the managed mode before moving.')
            if mode == 'nav' and self._active is not None and self._active.cancel_requested:
                raise RuntimeError('Navigation cancellation is still pending; motion permission remains idle.')
            if mode == 'nav' and self._planning_lock.locked():
                raise RuntimeError('Wait for the current route preview before enabling navigation.')
            if mode == 'manual' and self._active is not None:
                raise RuntimeError('Cancel the active navigation goal before manual takeover.')
            if mode != self._mode:
                self._manual_at = time.monotonic() if mode == 'manual' else None
                self._node.publish_manual(0.0, 0.0, 0.0)
            self._mode = mode
            self._node.publish_mode(mode)

    def teleop(self, x, y, yaw):
        values = (_number(x, 'x'), _number(y, 'y'), _number(yaw, 'yaw'))
        with self._lock:
            self._require_running()
            if self._mode != 'manual':
                raise RuntimeError('Manual control is not enabled.')
            self._manual_at = time.monotonic()
            self._node.publish_manual(*values)

    def set_initial_pose(self, pose):
        x = _number(pose['x'], 'x')
        y = _number(pose['y'], 'y')
        yaw = _number(pose['yaw'], 'yaw')
        if pose.get('frame_id', 'map') != 'map':
            raise ValueError('Initial pose must be expressed in the map frame.')
        with self._lock:
            self._require_running()
            if self._active is not None or self._mode != 'idle':
                raise RuntimeError('Set the initial pose only while idle with no active goal.')
            if self._map is None or self._map_key is None:
                raise RuntimeError('Wait for the selected map before setting the initial pose.')
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            message.header.stamp = self._node.get_clock().now().to_msg()
            message.pose.pose.position.x = x
            message.pose.pose.position.y = y
            message.pose.pose.orientation.z = math.sin(yaw / 2.0)
            message.pose.pose.orientation.w = math.cos(yaw / 2.0)
            message.pose.covariance[0] = 0.25 ** 2
            message.pose.covariance[7] = 0.25 ** 2
            message.pose.covariance[35] = math.radians(15.0) ** 2
            self._amcl_seen = False
            self._amcl_covariance = None
            self._initial_pose_map_key = self._map_key
            self._initial_pose_stamp_ns = self._stamp_ns(message)
            self._node.initial_pose.publish(message)
            self._reset_initial_refresh()
            now = time.monotonic()
            self._initial_refresh_due = now + self.INITIAL_REFRESH_DELAY
            self._initial_refresh_deadline = now + self.INITIAL_REFRESH_TIMEOUT

    def _reset_initial_refresh(self):
        self._initial_refresh_due = None
        self._initial_refresh_deadline = None
        self._initial_refresh_future = None
        self._initial_refresh_attempts = 0
        self._initial_refresh_error = None

    def _refresh_initial_pose(self):
        """Ask AMCL for a fresh scan estimate, never a velocity or a goal.

        Initial AMCL output may carry the scan timestamp just before the pose
        submission. Keep the stale-message rejection and request a later scan.
        The ROS timer polls futures; it never blocks waiting for this service.
        """
        with self._lock:
            if self._initial_refresh_due is None:
                return
            if (self._closing or self._amcl_seen or self._active is not None
                    or self._mode != 'idle' or self._initial_pose_stamp_ns is None
                    or self._map_key is None or self._initial_pose_map_key != self._map_key):
                self._initial_refresh_due = None
                self._initial_refresh_future = None
                return
            now = time.monotonic()
            if now >= self._initial_refresh_deadline:
                self._initial_refresh_error = 'AMCL stationary refresh timed out; localization remains unconfirmed.'
                self._initial_refresh_due = None
                self._initial_refresh_future = None
                return
            if now < self._initial_refresh_due:
                return
            pending = self._initial_refresh_future
            if pending is not None:
                if not pending.done():
                    return
                try:
                    pending.result()
                except Exception as error:
                    self._initial_refresh_error = str(error)
                self._initial_refresh_future = None
            if self._initial_refresh_attempts >= self.INITIAL_REFRESH_ATTEMPTS:
                self._initial_refresh_error = self._initial_refresh_error or 'No fresh AMCL estimate after stationary refresh.'
                self._initial_refresh_due = None
                return
            self._initial_refresh_attempts += 1
            self._initial_refresh_due = now + self.INITIAL_REFRESH_INTERVAL
            try:
                client = self._node.nomotion_update
                if not client.service_is_ready():
                    self._initial_refresh_error = 'AMCL stationary refresh service is not ready.'
                    return
                self._initial_refresh_future = client.call_async(Empty.Request())
                self._initial_refresh_error = None
            except Exception as error:
                self._initial_refresh_error = str(error)

    def plan_path(self, start, goal, timeout=5.0):
        """Compute a path without moving. Call from an HTTP/background thread.

        The ROS executor continues in its own thread. A deadline also covers
        goal acceptance, and a late acceptance after timeout is canceled.
        """
        timeout = _number(timeout, 'timeout')
        if timeout <= 0:
            raise ValueError('timeout must be positive')
        started = time.monotonic()
        if not self._planning_lock.acquire(timeout=timeout):
            raise TimeoutError('Another path preview is still running.')
        try:
            remaining = timeout - (time.monotonic() - started)
            if remaining <= 0:
                raise TimeoutError('Path-planning deadline expired while waiting.')
            return self._plan_path_impl(start, goal, remaining)
        finally:
            self._planning_lock.release()

    def _plan_path_impl(self, start, goal, timeout):
        completed = threading.Event()
        abandoned = threading.Event()
        plan_lock = threading.RLock()
        state = {'handle': None, 'path': None, 'error': None}
        with self._lock:
            self._require_running()
            if self._active is not None or self._mode != 'idle':
                raise RuntimeError('Preview paths only while idle, so previews cannot preempt mission planning.')
            client = self._node.planner
            if not client.server_is_ready():
                raise RuntimeError('ComputePathToPose action server is not available.')
            message = ComputePathToPose.Goal()
            stamp = self._node.get_clock().now().to_msg()
            for target, values in ((message.goal, goal), (message.start, start)):
                if values is None:
                    continue
                if values.get('frame_id', 'map') != 'map':
                    raise ValueError('Planning poses must be expressed in the map frame.')
                target.header.frame_id = 'map'
                target.header.stamp = stamp
                target.pose.position.x = _number(values['x'], 'x')
                target.pose.position.y = _number(values['y'], 'y')
                yaw = _number(values.get('yaw', 0.0), 'yaw')
                target.pose.orientation.z = math.sin(yaw / 2.0)
                target.pose.orientation.w = math.cos(yaw / 2.0)
            message.use_start = bool(start)
            message.planner_id = ''

        def result_ready(future):
            try:
                result = future.result()
                if result.status != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError('Path planning ended with ROS status ' + str(result.status))
                path = result.result.path
                if path.header.frame_id != 'map' or not path.poses:
                    raise RuntimeError('Planner returned an empty path or a non-map frame.')
                points = [{'x': _number(p.pose.position.x, 'path.x'),
                           'y': _number(p.pose.position.y, 'path.y')} for p in path.poses]
                with plan_lock:
                    state['path'] = points
            except Exception as error:
                with plan_lock:
                    state['error'] = str(error)
            finally:
                completed.set()

        def accepted(future):
            try:
                handle = future.result()
                if not handle.accepted:
                    raise RuntimeError('Nav2 rejected the path-planning request.')
                with plan_lock:
                    state['handle'] = handle
                    if abandoned.is_set():
                        handle.cancel_goal_async()
                        return
                handle.get_result_async().add_done_callback(result_ready)
            except Exception as error:
                with plan_lock:
                    state['error'] = str(error)
                completed.set()

        client.send_goal_async(message).add_done_callback(accepted)
        if not completed.wait(timeout=timeout):
            with plan_lock:
                abandoned.set()
                if state['handle'] is not None:
                    state['handle'].cancel_goal_async()
            raise TimeoutError('Path planning did not finish within %.2f seconds.' % timeout)
        with plan_lock:
            if state['error'] is not None:
                raise RuntimeError(state['error'])
            if state['path'] is None:
                raise RuntimeError('Path planning completed without a path.')
            return state['path']

    def send_goal(self, goal, on_result):
        request = dict(goal)
        for axis in ('x', 'y', 'yaw'):
            request[axis] = _number(request[axis], axis)
        if request.get('frame_id', 'map') != 'map':
            raise ValueError('Navigation goals must be expressed in the map frame.')
        if not callable(on_result):
            raise TypeError('on_result must be callable')
        with self._lock:
            self._require_running()
            if self._cancel_unconfirmed:
                raise RuntimeError('Navigation cancellation was not confirmed; restart the managed mode before sending goals.')
            if self._active is not None:
                raise RuntimeError('Only one console navigation goal may be active.')
            if self._mode != 'nav':
                raise RuntimeError('Navigation control is not enabled.')
            if not self._node.navigator.server_is_ready():
                self._mode = 'idle'
                self._node.publish_mode('idle')
                raise RuntimeError('NavigateToPose action server is not available.')
            pending = _PendingGoal(request=request, callback=on_result)
            self._active = pending
            self._feedback = {'state': 'SENDING', 'id': request.get('id'),
                              'token': request.get('token'), 'map_id': request.get('map_id')}
            message = NavigateToPose.Goal()
            message.pose.header.frame_id = 'map'
            message.pose.header.stamp = self._node.get_clock().now().to_msg()
            message.pose.pose.position.x = request['x']
            message.pose.pose.position.y = request['y']
            message.pose.pose.orientation.z = math.sin(request['yaw'] / 2.0)
            message.pose.pose.orientation.w = math.cos(request['yaw'] / 2.0)
            message.behavior_tree = ''
            try:
                future = self._node.navigator.send_goal_async(
                    message, feedback_callback=lambda feedback: self._on_feedback(pending, feedback))
                future.add_done_callback(lambda response: self._on_goal_response(pending, response))
            except Exception as error:
                self._active = None
                self._mode = 'idle'
                self._node.publish_mode('idle')
                self._feedback = {'state': 'ERROR', 'reason': str(error)}
                raise

    def cancel_goal(self):
        with self._lock:
            self._mode = 'idle'
            self._manual_at = None
            if self._node is not None:
                self._node.publish_mode('idle')
                self._node.publish_manual(0.0, 0.0, 0.0)
            pending = self._active
            if pending is None:
                return
            pending.cancel_requested = True
            if pending.cancel_at is None:
                pending.cancel_at = time.monotonic()
            self._feedback['cancel_requested'] = True
            if pending.handle is not None:
                self._request_cancel(pending)

    def _request_cancel(self, pending):
        if pending.cancel_sent or pending.handle is None:
            return
        pending.cancel_sent = True
        try:
            future = pending.handle.cancel_goal_async()
            future.add_done_callback(lambda response: self._on_cancel_response(pending, response))
        except Exception as error:
            pending.cancel_sent = False
            self._feedback['cancel_error'] = str(error)

    def _on_cancel_response(self, pending, future):
        with self._lock:
            if self._active is not pending:
                return
            try:
                response = future.result()
                self._feedback['cancel_acknowledged'] = bool(response.goals_canceling)
                self._feedback['cancel_return_code'] = int(response.return_code)
            except Exception as error:
                self._feedback['cancel_error'] = str(error)
            # An acknowledgement is not a terminal result. Wait for get_result_async.

    def _on_goal_response(self, pending, future):
        try:
            handle = future.result()
            accepted = bool(handle.accepted)
        except Exception as error:
            self._finish(pending, 'ERROR', {'reason': str(error), 'phase': 'goal_response'})
            return
        if not accepted:
            self._finish(pending, 'REJECTED', {'reason': 'Nav2 rejected this goal', 'accepted': False})
            return
        with self._lock:
            if self._active is not pending:
                # A close may race an acceptance. Never leave a late goal permitted.
                try:
                    handle.cancel_goal_async()
                except Exception as error:
                    logging.getLogger(__name__).warning('Late goal cancellation failed: %s', error)
                return
            pending.handle = handle
            self._feedback['state'] = 'ACCEPTED'
            self._feedback['goal_uuid'] = bytes(handle.goal_id.uuid).hex()
            try:
                result_future = handle.get_result_async()
                result_future.add_done_callback(lambda result: self._on_result(pending, result))
                if pending.cancel_requested or self._closing:
                    self._request_cancel(pending)
            except Exception as error:
                self._request_cancel(pending)
                self._finish(pending, 'ERROR', {'reason': str(error), 'phase': 'result_subscription'})

    def _on_feedback(self, pending, message):
        with self._lock:
            if self._active is not pending:
                return
            feedback = message.feedback
            self._feedback.update({
                'distance_remaining': float(feedback.distance_remaining),
                'navigation_time': feedback.navigation_time.sec + feedback.navigation_time.nanosec / 1e9,
                'estimated_time_remaining': feedback.estimated_time_remaining.sec
                + feedback.estimated_time_remaining.nanosec / 1e9,
                'number_of_recoveries': int(feedback.number_of_recoveries),
                'current_pose': {'x': float(feedback.current_pose.pose.position.x),
                                 'y': float(feedback.current_pose.pose.position.y),
                                 'yaw': _yaw(feedback.current_pose.pose.orientation),
                                 'frame_id': feedback.current_pose.header.frame_id},
            })

    def _on_result(self, pending, future):
        try:
            result = future.result()
            states = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                      GoalStatus.STATUS_CANCELED: 'CANCELED',
                      GoalStatus.STATUS_ABORTED: 'ABORTED'}
            self._finish(pending, states.get(result.status, 'ERROR'),
                         {'ros_status': int(result.status)})
        except Exception as error:
            self._finish(pending, 'ERROR', {'reason': str(error), 'phase': 'result'})

    def _finish(self, pending, status, detail):
        with self._lock:
            if self._active is not pending:
                return
            if detail.get('phase') == 'cancel_timeout' and detail.get('cancel_confirmed') is False:
                self._cancel_unconfirmed = True
                self._cancel_fault_reason = detail.get('reason') or 'Nav2 cancellation was not confirmed.'
                detail = dict(detail, requires_mode_restart=True)
            self._active = None
            self._mode = 'idle'
            if self._node is not None:
                self._node.publish_mode('idle')
            detail = dict(detail, id=pending.request.get('id'), token=pending.request.get('token'),
                          map_id=pending.request.get('map_id'),
                          goal_uuid=self._feedback.get('goal_uuid'),
                          cancel_requested=pending.cancel_requested,
                          feedback=copy.deepcopy(self._feedback))
            self._feedback['state'] = status
            pending.done.set()
        # User code may acquire the mission lock or immediately send the next
        # goal. Keep it outside the executor/ROS state lock to avoid inversion.
        def deliver():
            try:
                pending.callback(status, detail)
            except Exception as error:
                logging.getLogger(__name__).error('Goal result callback failed: %s', error)
            finally:
                with self._lock:
                    self._callback_threads.discard(threading.current_thread())

        worker = threading.Thread(target=deliver, name='robocup-goal-result', daemon=True)
        with self._lock:
            self._callback_threads.add(worker)
        worker.start()


class _BackendNode(Node if _ROS_AVAILABLE else object):
    def __init__(self, backend, context):
        super().__init__('robocup_console_bridge', context=context)
        self.backend = backend
        sensors = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.search_speech = self.create_publisher(String, '/robocup/search/speech', 10)
        self.create_subscription(String, '/robocup/search/detections', self.on_object_detections, 5)
        self.create_subscription(String, '/robocup/search/vision_status', self.on_vision_status, 5)
        self.mode = self.create_publisher(String, '/robocup/control_mode', 1)
        self.manual = self.create_publisher(Twist, '/robocup/manual_cmd_vel', 1)
        self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.nomotion_update = self.create_client(Empty, '/request_nomotion_update')
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, sensors)
        self.create_subscription(Odometry, '/odom_combined', self.on_odom, sensors)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, latched)
        self.create_subscription(Float32, '/PowerVoltage', self.on_voltage, 1)
        self.create_subscription(String, '/robocup/guard_status', self.on_guard, 1)
        self.create_subscription(String, '/robocup/depth/status', self.on_depth, 1)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0), node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.timer = self.create_timer(0.10, self.tick)

    def publish_mode(self, mode):
        message = String()
        message.data = mode + "_depth" if getattr(self.backend, "_depth_required", False) and mode in ("nav", "manual") else mode
        self._safe_publish(self.mode, message)

    def publish_manual(self, x, y, yaw):
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = x, y, yaw
        self._safe_publish(self.manual, message)

    def _safe_publish(self, publisher, message):
        try:
            publisher.publish(message)
            return True
        except Exception as error:
            # An invalid context/publisher must revoke local permission without
            # preventing a genuine terminal action result from reaching the UI.
            with self.backend._lock:
                self.backend._runtime_error = str(error)
                self.backend._mode = 'idle'
            return False

    def on_vision_status(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict) or value.get("protocol") != 1:
                return
        except (ValueError, TypeError):
            return
        with self.backend._lock:
            self.backend._vision_status = value
            self.backend._vision_received = time.monotonic()

    def on_object_detections(self, message):
        if len(message.data)>200_000:
            return
        try:
            value = json.loads(message.data)
            if (not isinstance(value, dict) or value.get("protocol") != 1
                    or not isinstance(value.get("detections"), list)
                    or len(value["detections"])>100):
                return
        except (ValueError, TypeError):
            return
        with self.backend._lock:
            image = value.pop("image",None)
            if isinstance(image,str) and image.startswith("data:image/jpeg;base64,") and len(image)<150_000:
                self.backend._search_preview = {key:value.get(key) for key in ("stamp_ns","map_id","epoch","run_id")}
                self.backend._search_preview["image"] = image
            self.backend._object_detections.append(value)

    def on_map(self, message):
        width, height = int(message.info.width), int(message.info.height)
        valid_metadata = (width > 0 and height > 0 and len(message.data) == width * height
                          and math.isfinite(message.info.resolution) and message.info.resolution > 0
                          and message.header.frame_id == 'map')
        encoded = _map_digest_cells(message.data) if valid_metadata else None
        if encoded is None:
            with self.backend._lock:
                self.backend._map = None
                self.backend._map_key = None
                self.backend._amcl_seen = False
                self.backend._initial_pose_map_key = None
            return
        data = {'width': width, 'height': height, 'resolution': float(message.info.resolution),
                'origin': {'x': float(message.info.origin.position.x),
                           'y': float(message.info.origin.position.y),
                           'yaw': _yaw(message.info.origin.orientation)},
                'data': message.data[:] if isinstance(message.data, array) else list(message.data),
                'frame_id': message.header.frame_id}
        if not all(math.isfinite(value) for value in data['origin'].values()):
            return
        # A map-server reload is a new epoch even when pixels are unchanged.
        # Ignore header publication time so repeated copies of one map stay stable.
        identity = dict(data)
        identity.pop('data')
        identity['load_time'] = [message.info.map_load_time.sec,
                                 message.info.map_load_time.nanosec]
        digest = hashlib.sha256(json.dumps(identity, sort_keys=True).encode('utf-8'))
        digest.update(encoded)
        map_key = digest.hexdigest()
        with self.backend._lock:
            if map_key != self.backend._map_key:
                self.backend._map_key = map_key
                self.backend._initial_pose_map_key = None
                self.backend._initial_pose_stamp_ns = None
                self.backend._amcl_seen = False
                self.backend._amcl_covariance = None
                self.backend._reset_initial_refresh()
                self.backend._pose = None
                self.backend._tf_age = None
            self.backend._map = data
            self.backend._map_stamp = self.backend._stamp_ns(message) / 1e9
            self.backend._map_received = time.monotonic()

    def on_scan(self, message):
        # Filter and transform once per message, in the laser frame. The
        # browser receives plain numbers, never the ROS message.
        points = scan_points(message.ranges, message.angle_min, message.angle_increment,
                             message.range_min, message.range_max)
        stamp_ns = self.backend._stamp_ns(message)
        with self.backend._lock:
            self.backend._scan_received = time.monotonic()
            self.backend._scan_stamp = stamp_ns
            self.backend._scan = {'stamp_ns': stamp_ns,
                                  'frame_id': str(message.header.frame_id),
                                  'points': points}

    def on_odom(self, message):
        velocity = {'x': float(message.twist.twist.linear.x),
                    'y': float(message.twist.twist.linear.y),
                    'yaw': float(message.twist.twist.angular.z)}
        with self.backend._lock:
            self.backend._odom_received = time.monotonic()
            self.backend._odom_stamp = self.backend._stamp_ns(message)
            self.backend._odom_velocity = velocity if all(math.isfinite(v) for v in velocity.values()) else None

    def on_amcl(self, message):
        values = [float(message.pose.covariance[i]) for i in (0, 7, 35)]
        with self.backend._lock:
            backend = self.backend
            if (backend._map_key is None
                    or backend._initial_pose_map_key != backend._map_key
                    or backend._initial_pose_stamp_ns is None
                    or backend._stamp_ns(message) < backend._initial_pose_stamp_ns):
                return
            backend._amcl_seen = (message.header.frame_id == 'map'
                                  and all(math.isfinite(v) and v >= 0 for v in values))
            self.backend._amcl_covariance = values
            if backend._amcl_seen:
                backend._initial_refresh_due = None
                backend._initial_refresh_future = None
                backend._initial_refresh_error = None

    def on_voltage(self, message):
        if math.isfinite(message.data):
            with self.backend._lock:
                self.backend._voltage = float(message.data)
                self.backend._voltage_received = time.monotonic()

    def on_depth(self, message):
        try:
            payload=json.loads(message.data)
            if not isinstance(payload,dict) or payload.get("protocol")!=1:return
        except (ValueError,TypeError):return
        with self.backend._lock:
            self.backend._depth_status=payload
            self.backend._depth_received=time.monotonic()

    def on_guard(self, message):
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict) or payload.get('protocol') != 1:
                return
        except (ValueError, TypeError):
            return
        with self.backend._lock:
            self.backend._guard = payload
            self.backend._guard_received = time.monotonic()

    def tick(self):
        backend = self.backend
        expired_cancel = None
        with backend._lock:
            if backend._mode == 'manual' and (backend._manual_at is None
                    or time.monotonic() - backend._manual_at > backend.MANUAL_LEASE):
                backend._mode = 'idle'
                backend._manual_at = None
                self.publish_manual(0.0, 0.0, 0.0)
            self.publish_mode(backend._mode)
            if (backend._active is not None and backend._active.cancel_at is not None
                    and time.monotonic() - backend._active.cancel_at > backend.CANCEL_TIMEOUT):
                expired_cancel = backend._active
        if expired_cancel is not None:
            backend._finish(expired_cancel, 'ERROR', {
                'reason': 'Cancellation was not confirmed by a terminal Nav2 result within 3 seconds.',
                'cancel_confirmed': False, 'phase': 'cancel_timeout',
            })
        backend._refresh_initial_pose()
        if backend._discovery_at is None or time.monotonic() - backend._discovery_at >= 0.50:
            names = {'wheeltec_robot', 'turn_on_robot', 'wheeltec_robot_node', 'base_serial',
                     'ekf_filter_node', 'carto_ekf_filter_node', 'slam_toolbox', 'amcl',
                     'map_server', 'controller_server', 'planner_server', 'behavior_server',
                     'bt_navigator', 'waypoint_follower', 'waypoint_cycle', 'nav2_container',
                     'lslidar_driver_node', 'robocup_velocity_guard', 'auto_recharger'}
            try:
                discovered = {namespace.rstrip('/') + '/' + name
                              for name, namespace in self.get_node_names_and_namespaces()
                              if name in names or name.startswith('robot_state_publisher')}
                # Also detect renamed drivers/mappers through their endpoints.
                for topic in ('/odom', '/odom_combined', '/scan', '/map', '/robot_description'):
                    for endpoint in self.get_publishers_info_by_topic(topic):
                        discovered.add(endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name)
                with backend._lock:
                    backend._conflict_nodes = sorted(discovered)
                    backend._discovery_error = None
                    backend._discovery_at = time.monotonic()
            except Exception as error:
                with backend._lock:
                    backend._discovery_error = str(error)
                    backend._discovery_at = time.monotonic()
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_footprint', Time(),
                                                        timeout=Duration(seconds=0.0))
            stamp = transform.header.stamp.sec * 1_000_000_000 + transform.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            pose = {'x': float(transform.transform.translation.x),
                    'y': float(transform.transform.translation.y),
                    'yaw': _yaw(transform.transform.rotation), 'frame_id': 'map'}
            with backend._lock:
                backend._pose = pose
                backend._pose_stamp = stamp / 1e9
                backend._tf_age = max(0.0, age) if stamp and age >= -2.0 else None
                backend._tf_error = None
        except Exception as error:
            with backend._lock:
                backend._tf_age = None
                backend._tf_error = str(error)
