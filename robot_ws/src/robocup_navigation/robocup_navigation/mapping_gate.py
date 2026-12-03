"""Bounded translation OR rotation sampling for the Humble SLAM front end.

The gate keeps raw scan stamps and pairs accepted SLAM poses with odometry
at that stamp. During mapping it owns the map-to-odometry TF.
"""
import math
from collections import OrderedDict, deque

import numpy as np

from .depth_filter import rotation_matrix

class MotionScanGate:
    def __init__(self, distance=0.12, heading=0.08, period=0.20, refresh=2.0):
        values=(distance,heading,period,refresh)
        if not all(math.isfinite(x) and x>0 for x in values) or refresh<period:
            raise ValueError('Invalid mapping scan gate thresholds')
        self.distance,self.heading,self.period,self.refresh=values
        self.last=None
        self.forwarded=0

    def accept(self, stamp, x, y, yaw):
        if not all(math.isfinite(v) for v in (stamp,x,y,yaw)) or stamp<=0:
            return False
        if self.last is not None:
            t,px,py,pa=self.last
            dt=stamp-t
            if dt<self.period:
                return False
            moved=math.hypot(x-px,y-py)>=self.distance
            turned=abs(math.atan2(math.sin(yaw-pa),math.cos(yaw-pa)))>=self.heading
            # slam_toolbox 2.6.10 skips scans 2..4 even with zero min distance.
            # Five bounded startup scans get beyond that gate while stationary.
            if self.forwarded>=5 and not (moved or turned or dt>=self.refresh):
                return False
        self.last=(stamp,x,y,yaw)
        self.forwarded+=1
        return True


class MappingCorrection:
    """Hold the latest SLAM correction only while its source measurement is fresh."""

    def __init__(self, maximum_age):
        if not math.isfinite(maximum_age) or maximum_age <= 0:
            raise ValueError("Invalid maximum pose age")
        self.max_age_ns = int(maximum_age * 1e9)
        self.sent_odometry = OrderedDict()
        self.stamp_ns = 0
        self.transform = None

    def remember_scan(self, stamp_ns, translation, rotation):
        self.sent_odometry[stamp_ns] = (translation, rotation)
        # At most 5 scans/s, for a SLAM response deadline of 5 s by default.
        if len(self.sent_odometry) > 128:
            self.sent_odometry.popitem(last=False)

    def update(self, stamp_ns, now_ns, map_position, map_rotation):
        if stamp_ns <= self.stamp_ns or not 0 <= now_ns - stamp_ns <= self.max_age_ns:
            return False
        odometry = self.sent_odometry.pop(stamp_ns, None)
        if odometry is None:
            return False
        odom_position, odom_rotation = odometry
        if not all(math.isfinite(v) for v in (*map_position, *odom_position)):
            return False
        # T_map_odom = T_map_base * inverse(T_odom_base). Keep the full 3D
        # odometry transform (the scan gate alone uses planar motion).
        map_q = np.asarray(map_rotation, dtype=float)
        odom_q = np.asarray(odom_rotation, dtype=float)
        map_norm = np.linalg.norm(map_q)
        odom_norm = np.linalg.norm(odom_q)
        if not all(math.isfinite(n) and n > 1e-9 for n in (map_norm, odom_norm)):
            return False
        a = map_q / map_norm
        b = odom_q / odom_norm
        b[:3] *= -1  # unit quaternion inverse
        xyz = a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3])
        w = a[3] * b[3] - np.dot(a[:3], b[:3])
        rotation = (*xyz, w)
        position = np.asarray(map_position) - rotation_matrix(rotation) @ odom_position
        self.transform = (tuple(map(float, position)), tuple(map(float, rotation)))
        self.stamp_ns = stamp_ns
        return True

    def current(self, now_ns):
        if self.stamp_ns and 0 <= now_ns - self.stamp_ns <= self.max_age_ns:
            return self.transform
        return None


def main(args=None):
    import json
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

    class MappingScanGate(Node):
        def __init__(self):
            super().__init__('robocup_mapping_scan_gate')
            defaults = {
                'input_topic': '/scan', 'output_topic': '/robocup/mapping_scan',
                'odom_frame': 'odom_combined', 'base_frame': 'base_footprint', 'map_frame': 'map',
                'travel_distance': 0.12, 'travel_heading': 0.08,
                'minimum_interval': 0.20, 'stationary_refresh': 2.0,
                'maximum_age': 0.5, 'maximum_pose_age': 5.0,
            }
            for key, value in defaults.items():
                self.declare_parameter(key, value)
            config = {key: self.get_parameter(key).value for key in defaults}
            self.odom_frame = config['odom_frame']
            self.base_frame = config['base_frame']
            self.map_frame = config['map_frame']
            self.max_age = float(config['maximum_age'])
            if not math.isfinite(self.max_age) or self.max_age <= 0:
                raise ValueError('Invalid maximum_age')
            self.gate = MotionScanGate(config['travel_distance'], config['travel_heading'],
                                       config['minimum_interval'], config['stationary_refresh'])
            self.correction = MappingCorrection(config['maximum_pose_age'])
            self.clock_ns = 0
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.tf_publisher = TransformBroadcaster(self)
            self.queue = deque()
            self.received = self.expired = self.overflow = self.tf_sent = 0
            self.tf_error = None
            self.output = self.create_publisher(LaserScan, config['output_topic'], qos_profile_sensor_data)
            self.status = self.create_publisher(String, '/robocup/mapping_scan_status', 1)
            self.sub = self.create_subscription(LaserScan, config['input_topic'], self.receive, qos_profile_sensor_data)
            self.pose_sub = self.create_subscription(PoseWithCovarianceStamped, 'pose', self.receive_pose, 10)
            self.timer = self.create_timer(0.02, self.process)
            self.tf_timer = self.create_timer(0.05, self.publish_correction)
            self.status_timer = self.create_timer(1.0, self.report)

        def receive(self, message):
            self.received += 1
            if len(self.queue) >= 8:
                self.queue.popleft()
                self.overflow += 1
            self.queue.append(message)

        def process(self):
            now_ns = self.get_clock().now().nanoseconds
            if now_ns < self.clock_ns:
                # Discard timestamped state across a simulator rewind or clock step.
                self.queue.clear()
                self.correction.sent_odometry.clear()
                self.correction.stamp_ns = 0
                self.correction.transform = None
                self.gate.last = None
                self.gate.forwarded = 0
            self.clock_ns = now_ns
            while self.queue:
                message = self.queue[0]
                stamp = Time.from_msg(message.header.stamp)
                age = (now_ns - stamp.nanoseconds) / 1e9
                if age > self.max_age or age < -0.1:
                    self.queue.popleft()
                    self.expired += 1
                    continue
                try:
                    tf = self.buffer.lookup_transform(self.odom_frame, self.base_frame, stamp)
                except TransformException as error:
                    self.tf_error = str(error)
                    return
                self.queue.popleft()
                self.tf_error = None
                p = tf.transform.translation
                q = tf.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                if self.gate.accept(stamp.nanoseconds / 1e9, p.x, p.y, yaw):
                    self.correction.remember_scan(stamp.nanoseconds, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
                    self.output.publish(message)

        def receive_pose(self, message):
            if message.header.frame_id != self.map_frame:
                return
            p = message.pose.pose.position
            q = message.pose.pose.orientation
            self.correction.update(Time.from_msg(message.header.stamp).nanoseconds,
                                   self.get_clock().now().nanoseconds,
                                   (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

        def publish_correction(self):
            now = self.get_clock().now()
            correction = self.correction.current(now.nanoseconds)
            if correction is None:
                return
            position, rotation = correction
            message = TransformStamped()
            message.header.frame_id = self.map_frame
            message.child_frame_id = self.odom_frame
            message.header.stamp = now.to_msg()
            p = message.transform.translation
            q = message.transform.rotation
            p.x, p.y, p.z = position
            q.x, q.y, q.z, q.w = rotation
            self.tf_publisher.sendTransform(message)
            self.tf_sent += 1

        def report(self):
            now_ns = self.get_clock().now().nanoseconds
            pose_age = (now_ns - self.correction.stamp_ns) / 1e9 if self.correction.stamp_ns else None
            message = String()
            message.data = json.dumps({
                'received': self.received, 'forwarded': self.gate.forwarded, 'expired': self.expired,
                'overflow': self.overflow, 'queued': len(self.queue), 'tf_error': self.tf_error,
                'map_tf_sent': self.tf_sent, 'slam_pose_age': pose_age,
                'map_tf_active': self.correction.current(now_ns) is not None,
            })
            self.status.publish(message)

    rclpy.init(args=args)
    node = None
    try:
        node = MappingScanGate()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
