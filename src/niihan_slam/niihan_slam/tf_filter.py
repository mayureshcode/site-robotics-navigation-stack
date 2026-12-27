"""Single public odometry and local TF authority for the preview stack."""
from collections import deque
import json

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from .authority import Authorities
from .odometry import (Gate, MapAlignment, covariance, fresh, glim_base, inverse,
                       matrix, planar, vector)
from .tuning import GLIM_INPUT, WHEEL_INPUT


def pose_of(msg):
    pose = msg.pose.pose
    return matrix(pose.position, pose.orientation)


def transform_of(msg):
    return matrix(msg.transform.translation, msg.transform.rotation)


def assign(p, q, t):
    p.x, p.y, p.z = t[:3, 3].tolist()
    q.x, q.y, q.z, q.w = Rotation.from_matrix(t[:3, :3]).as_quat().tolist()


def tf(parent, child, stamp, pose):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp = Time(nanoseconds=stamp).to_msg()
    msg.child_frame_id = child
    assign(msg.transform.translation, msg.transform.rotation, pose)
    return msg


class TfFilter(Node):
    def __init__(self):
        super().__init__('lio_tf_filter')
        param = self.declare_parameter
        self.mapping = param('mapping', True).value
        self.mode = param('mode', 'glim').value
        self.sim = self.get_parameter('use_sim_time').value
        self.gyro_scale = param('gyro_scale', 1.).value
        self.imu_offset = round(param('imu_offset', 0.).value * 1e9)
        self.offset = round(param('tf_offset', 0.).value * 1e9)
        self.cfg = dict(mode=self.mode, max_age=param('max_age', .8).value,
                        future_tolerance=param('future_tolerance', .03).value,
                        imu_tolerance=param('imu_tolerance', .12).value)
        self.gap = param('max_interpolation_gap', .25).value
        self.mount = np.array(param('lidar_imu', [0.]*7).value)
        self.variances = {}
        for source in ('wheel', 'glim'):
            for field in ('pose', 'twist'):
                key = source + '_' + field + '_variance'
                self.variances[key] = covariance(param(key, [1.]*3).value)
        self.gate = Gate(self.cfg)
        self.align = MapAlignment(self.gap)
        self.gyros = deque(maxlen=1024)
        self.tilt = np.eye(4)
        self.pub = self.create_publisher(TFMessage, '/tf', 100)
        self.public = self.create_publisher(Odometry, '/odom', 10)
        # Static mounts only. Never look up a transform produced by this node.
        self.mounts = Buffer()
        self.create_subscription(TFMessage, '/tf_static', self.static_tf,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if self.mapping:
            self.create_subscription(TFMessage, '/niihan/lio/tf', self.correction, 100)
        if self.mode in ('glim', 'ekf'):
            self.listen(Imu, '/niihan/imu/data', self.imu, qos_profile_sensor_data)
            self.listen(Odometry, '/glim_ros/odom', self.glim, 20)
        if self.mode in ('wheel', 'ekf'):
            self.listen(Odometry, '/niihan/wheel/odom', self.wheel, qos_profile_sensor_data)
        if self.mode == 'ekf':
            self.inputs = {k: self.create_publisher(Odometry, topic, 20) for k, topic in
                           [('glim', GLIM_INPUT), ('wheel', WHEEL_INPUT)]}
            self.listen(Odometry, '/odometry/filtered', self.filtered, 20)
        model = param('model_edges', '').value
        self.authorities = Authorities(json.loads(model), self.mapping) if model else None
        if self.authorities:
            self.create_subscription(TFMessage, '/tf', self.monitor_tf, 100)
            self.create_timer(.5, self.check_authorities)
        self.get_logger().info(f'Odometry mode {self.mode}, mapping={self.mapping}')

    def now(self):
        return self.get_clock().now().nanoseconds

    def warn(self, exc):
        self.get_logger().warning(f'Odometry rejected: {exc}', throttle_duration_sec=3.)

    def listen(self, kind, topic, function, qos):
        def callback(msg):
            try:
                stamp = Time.from_msg(msg.header.stamp).nanoseconds
                if kind is not Imu and not fresh(stamp, self.now(), self.cfg):
                    raise ValueError(f'{topic} timestamp out of bounds')
                function(msg, stamp)
            except (TransformException, ValueError, OverflowError) as exc:
                self.warn(exc)
        self.create_subscription(kind, topic, callback, qos)

    def monitor_tf(self, msg):
        for t in msg.transforms:
            self.authorities.observe(t.header.frame_id, t.child_frame_id, False)

    def check_authorities(self):
        def names(topic):
            return [p.node_name if p.node_namespace == '/' else p.node_namespace + '/' + p.node_name
                    for p in self.get_publishers_info_by_topic(topic)]
        required = {'/odom': 'lio_tf_filter', '/robot_description': 'robot_state_publisher',
                    '/tf_static': 'robot_state_publisher'}
        if self.mode == 'ekf':
            required.update({GLIM_INPUT: 'lio_tf_filter', WHEEL_INPUT: 'lio_tf_filter',
                             '/odometry/filtered': 'local_ekf'})
        publishers = {}
        for topic, owner in required.items():
            resolved = self.resolve_topic_name(topic)
            publishers[resolved] = (owner, names(resolved))
        self.authorities.check(names('/tf'), publishers)

    def static_tf(self, msg):
        for t in msg.transforms:
            if self.authorities:
                self.authorities.observe(t.header.frame_id, t.child_frame_id, True)
            if t.child_frame_id in ('odom', 'base_footprint', 'base_nav'):
                self.warn(f'unexpected static owner of {t.child_frame_id}')
                continue
            try:
                transform_of(t)
                self.mounts.set_transform_static(t, 'sensor_mount')
            except (TransformException, ValueError) as exc:
                self.warn(exc)

    def imu(self, msg, stamp):
        alias = self.sim and msg.header.frame_id == 'niihan/base_footprint/imu_sensor'
        if (msg.header.frame_id != 'imu_link' and not alias) or msg.angular_velocity_covariance[0] < 0:
            raise ValueError('expected gyro in imu_link')
        stamp += self.imu_offset
        gyro = self.gyro_scale * vector(msg.angular_velocity)
        self.gate.accept('imu', stamp, self.now())
        self.gyros.append((stamp, gyro))

    def glim(self, msg, stamp):
        if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'imu_link'):
            raise ValueError('GLIM must be uncorrected odom -> imu_link')
        if not self.gyros:
            raise ValueError('waiting for IMU')
        t, gyro = min(self.gyros, key=lambda item: abs(item[0]-stamp))
        if abs(stamp-t) > self.cfg['imu_tolerance']*1e9:
            raise ValueError('no time-matched gyro')
        mount = transform_of(self.mounts.lookup_transform('imu_link', 'base_footprint', Time()))
        actual = transform_of(self.mounts.lookup_transform('unitree_l2_link', 'imu_link', Time()))
        expected = Rotation.from_quat(self.mount[3:]).as_matrix()
        if (not np.allclose(actual[:3, :3], expected, atol=.001)
                or not np.allclose(actual[:3, 3], self.mount[:3], atol=.001)):
            raise ValueError('static lidar <- imu disagrees with T_lidar_imu')
        base, linear, angular = glim_base(pose_of(msg), mount, vector(msg.twist.twist.linear), gyro)
        self.source('glim', stamp, base, linear, angular)

    def wheel(self, msg, stamp):
        if msg.header.frame_id != 'odom' or msg.child_frame_id not in ('base_footprint', 'base_nav'):
            raise ValueError('wheel odometry must use odom and the robot base origin')
        pose = pose_of(msg)
        if not np.allclose(pose[:3, :3], planar(pose)[:3, :3], atol=.001):
            raise ValueError('wheel pose must be planar, with twist in child axes')
        self.source('wheel', stamp, planar(pose), vector(msg.twist.twist.linear),
                    vector(msg.twist.twist.angular))

    def source(self, key, stamp, base, linear, angular):
        self.gate.accept(key, stamp, self.now())
        msg = Odometry()
        msg.header.frame_id = 'odom'
        msg.header.stamp = Time(nanoseconds=stamp).to_msg()
        msg.child_frame_id = 'base_nav'
        flat = planar(base)
        assign(msg.pose.pose.position, msg.pose.pose.orientation, flat)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = linear[:2].tolist()
        msg.twist.twist.angular.z = float(angular[2])
        msg.pose.covariance = self.variances[key+'_pose_variance']
        msg.twist.covariance = self.variances[key+'_twist_variance']
        if self.mode == 'ekf':
            if key == 'glim':
                self.tilt = inverse(flat) @ base
            # Start in GLIM's local coordinate system, never at an arbitrary wheel origin.
            if key == 'glim' or 'glim' in self.gate.last:
                self.inputs[key].publish(msg)
        else:
            self.emit(msg, stamp, base)

    def filtered(self, msg, stamp):
        if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_nav'):
            raise ValueError('EKF frame mismatch')
        pose = pose_of(msg)
        vector(msg.twist.twist.linear)
        vector(msg.twist.twist.angular)
        for cov in (msg.pose.covariance, msg.twist.covariance):
            if not np.isfinite(cov).all() or min(cov[::7]) < 0:
                raise ValueError('invalid EKF covariance')
        if not self.gate.ready(self.now()):
            raise ValueError('EKF waiting for both fresh inputs')
        flat = planar(pose)
        assign(msg.pose.pose.position, msg.pose.pose.orientation, flat)
        self.emit(msg, stamp, flat @ self.tilt)

    def emit(self, msg, stamp, base):
        if self.authorities and not self.authorities.ready:
            raise ValueError('Waiting for unique TF and odometry authorities')
        self.gate.accept('output', stamp, self.now())
        self.public.publish(msg)
        self.pub.publish(TFMessage(transforms=[
            tf('odom', 'base_footprint', stamp+self.offset, base),
            tf('odom', 'base_nav', stamp+self.offset, planar(base))]))
        if self.mapping:
            self.align.local.append((stamp, base))
            self.flush()

    def correction(self, msg):
        for trans in msg.transforms:
            edge = (trans.header.frame_id, trans.child_frame_id)
            kind = {('map', 'odom'): 'global', ('odom', 'base_footprint'): 'base'}.get(edge)
            if kind:
                try:
                    stamp = Time.from_msg(trans.header.stamp).nanoseconds
                    if fresh(stamp, self.now(), self.cfg):
                        self.align.add(stamp, kind, transform_of(trans))
                except (ValueError, OverflowError) as exc:
                    self.warn(exc)
        self.flush()

    def flush(self):
        if self.authorities and not self.authorities.ready:
            return
        for stamp, pose in self.align.resolve(self.now(), self.cfg):
            self.pub.publish(TFMessage(transforms=[tf('map', 'odom', stamp+self.offset, pose)]))


def main():
    rclpy.init()
    node = TfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
