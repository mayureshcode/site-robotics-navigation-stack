"""Deterministic tests of the production frame, synchronization and freshness code."""
import importlib
import math
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from niihan_slam.cloud_queue import CloudQueue
from niihan_slam.odometry import (Gate, MapAlignment, glim_base, planar)

SEC = 10**9
CONFIG = dict(mode='ekf', max_age=.8, future_tolerance=.03, imu_tolerance=.12)


def pose(x=0., y=0., angle=0., tilt=0.):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', [tilt, 0, angle]).as_matrix()
    t[:2, 3] = [x, y]
    return t


def test_rotated_mount_and_lever_arm():
    # Origin is one metre along IMU x. World velocity +y, omega +z.
    base, linear, angular = glim_base(pose(0, 1, math.pi/2), pose(1, 0, -math.pi/2),
                                      np.array([0, 1, 0]), np.array([0, 0, 2]))
    np.testing.assert_allclose(base, pose(0, 2), atol=1e-9)
    np.testing.assert_allclose(linear, [-2, 1, 0], atol=1e-9)
    np.testing.assert_allclose(angular, [0, 0, 2], atol=1e-9)
    np.testing.assert_allclose(planar(pose(1, 0, .4, .3)), pose(1, 0, .4), atol=1e-9)


def test_rebase_preserves_global_pose_with_reverse_arrival_and_wrap():
    align = MapAlignment(.25)
    align.local.extend([(SEC, pose(2, 0, math.radians(179))),
                        (SEC+200000000, pose(4, 0, math.radians(-179)))])
    t = SEC+100000000
    expected = pose(3, 0, math.pi)
    np.testing.assert_allclose(align.interpolate(t), expected, atol=1e-10)
    align.add(t, 'global', pose(5, 3, .21))
    assert not list(align.resolve(t, CONFIG))
    align.add(t, 'base', pose(6, 4, 1.3, .08))
    [(stamp, correction)] = list(align.resolve(t+1000, CONFIG))
    assert stamp == t
    np.testing.assert_allclose(correction @ expected, pose(5, 3, .21) @ pose(6, 4, 1.3, .08), atol=1e-10)
    align.add(t, 'base', pose())
    assert not list(align.resolve(t, CONFIG))


def test_no_extrapolation_over_lost_tf():
    a = MapAlignment(.25)
    a.local.extend([(SEC, pose()), (2*SEC, pose())])
    for t in (SEC-1, SEC+1, 2*SEC+1):
        assert a.interpolate(t) is None
        a.add(t, 'base', pose())
        a.add(t, 'global', pose())
    assert not list(a.resolve(4*SEC, CONFIG))
    assert not a.pending


@pytest.mark.parametrize('mode', ['glim', 'wheel', 'ekf'])
def test_delayed_and_dropped_samples(mode):
    gate = Gate(dict(CONFIG, mode=mode))
    assert not gate.ready(SEC)
    gate.accept('wheel', SEC, SEC)
    assert gate.ready(SEC) == (mode == 'wheel')
    gate.accept('glim', SEC, SEC+400000000)
    assert gate.ready(SEC+400000000)
    for stamp in [0, SEC-1, SEC, SEC+40000000]:
        with pytest.raises(ValueError):
            gate.accept('wheel', stamp, SEC)
    gate.accept('glim', 2*SEC, 2*SEC)
    assert gate.ready(2*SEC) == (mode == 'glim')
    gate.accept('wheel', 2*SEC, 2*SEC)
    assert gate.ready(2*SEC)
    assert not gate.ready(3*SEC)
    with pytest.raises(ValueError):
        gate.accept('glim', 3*SEC, 4*SEC)


def vec():
    return NS(x=0., y=0., z=0., w=1.)


def transform():
    return NS(header=NS(), transform=NS(translation=vec(), rotation=vec()))


def message():
    return NS(header=NS(frame_id='odom', stamp=SEC), child_frame_id='base_footprint',
              pose=NS(pose=NS(position=vec(), orientation=vec()), covariance=[0.]*36),
              twist=NS(twist=NS(linear=vec(), angular=vec()), covariance=[0.]*36))


@pytest.fixture
def router(monkeypatch):
    # Replace ROS transport only. Exercise real constructor, subscriptions and callbacks.
    class Node:
        def __init__(self, name):
            self.inbox = {}
            self.sent = {}
            self.ns = SEC

        def create_subscription(self, typ, topic, callback, qos):
            self.inbox[topic] = callback

        def create_publisher(self, typ, topic, qos):
            assert topic not in self.sent
            self.sent[topic] = []
            return NS(publish=self.sent[topic].append)

        def declare_parameter(self, name, default):
            return NS(value=settings.get(name, default))

        def get_parameter(self, name):
            return NS(value=False)

        def get_clock(self):
            return NS(now=lambda: NS(nanoseconds=self.ns))

        def get_logger(self):
            return NS(warning=lambda *a, **kw: None, info=lambda *a: None)

    class FakeTime:
        def __init__(self, nanoseconds=0):
            self.nanoseconds = nanoseconds

        def to_msg(self):
            return self.nanoseconds

        @classmethod
        def from_msg(cls, stamp):
            return cls(stamp)

    settings = dict(lidar_imu=[0., 0., 0., 0., 0., 0., 1.])
    modules = {
        'rclpy': NS(), 'rclpy.node': NS(Node=Node), 'rclpy.time': NS(Time=FakeTime),
        'geometry_msgs.msg': NS(TransformStamped=transform), 'nav_msgs.msg': NS(Odometry=message),
        'rclpy.qos': NS(DurabilityPolicy=NS(TRANSIENT_LOCAL=1), QoSProfile=NS, qos_profile_sensor_data=1),
        'sensor_msgs.msg': NS(Imu=NS), 'tf2_msgs.msg': NS(TFMessage=NS),
        'tf2_ros': NS(TransformException=LookupError, Buffer=lambda: NS(lookup_transform=lambda *args: transform())),
    }
    for key, value in modules.items():
        monkeypatch.setitem(sys.modules, key, value)
    module = importlib.import_module('niihan_slam.tf_filter')

    def make(**params):
        settings.update(params)
        return module.TfFilter()

    yield make
    sys.modules.pop(module.__name__, None)


def send_glim(node):
    sample = message()
    sample.child_frame_id = 'imu_link'
    sample.header.stamp = node.ns
    sample.pose.pose.position.x = 2.
    gyro = NS(header=NS(frame_id='imu_link', stamp=node.ns), angular_velocity=vec(),
              angular_velocity_covariance=[0.]*9)
    node.inbox['/niihan/imu/data'](gyro)
    node.inbox['/glim_ros/odom'](sample)


@pytest.mark.parametrize('mode', ['glim', 'wheel', 'ekf'])
@pytest.mark.parametrize('mapping', [True, False])
def test_public_authority_and_sensor_loss(router, mode, mapping):
    n = router(mode=mode, mapping=mapping)
    assert '/odom' not in n.inbox and '/niihan/wheel/odom' not in n.sent
    if mode != 'wheel':
        send_glim(n)
    if mode != 'glim':
        raw = message()
        raw.pose.pose.position.x = 1.
        n.inbox['/niihan/wheel/odom'](raw)
        assert raw.child_frame_id == 'base_footprint'
    if mode == 'ekf':
        assert not n.sent['/odom']
        assert n.sent['/niihan/fusion/wheel'][0].child_frame_id == 'base_nav'
        result = message()
        result.child_frame_id = 'base_nav'
        result.pose.pose.position.x = 1.5
        n.inbox['/odometry/filtered'](result)
    expected = dict(glim=2., wheel=1., ekf=1.5)[mode]
    [out] = n.sent['/odom']
    assert out.pose.pose.position.x == expected and out.child_frame_id == 'base_nav'
    assert [t.child_frame_id for t in n.sent['/tf'][0].transforms] == ['base_footprint', 'base_nav']
    if mapping:
        pair = [transform(), transform()]
        for tr, (parent, child, x) in zip(pair, [('map', 'odom', 6.), ('odom', 'base_footprint', 2.)]):
            tr.header.frame_id, tr.child_frame_id, tr.header.stamp = parent, child, SEC
            tr.transform.translation.x = x
        n.inbox['/niihan/lio/tf'](NS(transforms=pair))
        assert n.sent['/tf'][1].transforms[0].transform.translation.x == 8.-expected
    else:
        assert '/niihan/lio/tf' not in n.inbox
    if mode == 'ekf':
        n.ns += SEC
        send_glim(n)
        result.header.stamp = n.ns
        n.inbox['/odometry/filtered'](result)
        assert len(n.sent['/odom']) == 1  # stale wheel even when EKF still predicts


def test_reject_bad_frame_quaternion_mount_and_nonfinite(router):
    n = router(mode='wheel')
    data = message()
    data.header.frame_id = 'map'
    n.inbox['/niihan/wheel/odom'](data)
    data.header.frame_id = 'odom'
    data.pose.pose.orientation.w = 0.
    n.inbox['/niihan/wheel/odom'](data)
    data.pose.pose.orientation.w = 1.
    data.twist.twist.linear.x = float('nan')
    n.inbox['/niihan/wheel/odom'](data)
    assert not n.sent['/odom']
    g = router(mode='glim', lidar_imu=[1., 0., 0., 0., 0., 0., 1.])
    send_glim(g)
    assert not g.sent['/odom']


def test_cloud_waits_for_tf_and_expires():
    state = NS(time=SEC, ready=False)
    done = []
    q = CloudQueue(lambda: state.time, lambda msg: state.ready, done.append)
    msg = NS(header=NS(stamp=NS(sec=1, nanosec=0)))
    q.push(msg)
    assert not done
    state.ready = True
    q.drain()
    q.push(msg)
    assert done == [msg]
    state.time = 4*SEC
    q.push(NS(header=NS(stamp=NS(sec=2, nanosec=0))))
    assert not q.pending and done == [msg]


def test_metrics_use_common_times_and_relative_origins():
    from pathlib import Path
    import runpy
    metrics = runpy.run_path(str(Path(__file__).resolve().parents[2]/'scripts/measure_odometry.py'))['metrics']
    samples = [[1+i/10, .05, 0., i*.1, math.pi/2] for i in range(11)]
    truth = [[1+i/20, -10+i*.05, 2., 0.] for i in range(21)]
    out = metrics(samples, truth)
    assert out['xy_rmse_m'] < 1e-10 and out['yaw_rmse_deg'] < 1e-10
    assert out['hz'] == 10. and out['age_ms_p50_p95'] == [50., 50.]
    with pytest.raises(ValueError):
        metrics(samples, truth[::10])
