"""Frame math and timestamp policies shared by the ROS router and offline tests."""
from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation


def vector(x):
    v = np.array([x.x, x.y, x.z], dtype=float)
    if not np.isfinite(v).all():
        raise ValueError('non-finite vector')
    return v


def matrix(p, q):
    quat = np.array([q.x, q.y, q.z, q.w])
    if not math.isclose(np.linalg.norm(quat), 1., abs_tol=.001):
        raise ValueError('expected a unit quaternion')
    t = np.eye(4)
    t[:3, 3] = vector(p)
    t[:3, :3] = Rotation.from_quat(quat).as_matrix()
    return t


def yaw(t):
    return math.atan2(t[1, 0], t[0, 0])


def planar(t):
    flat = np.eye(4)
    flat[:2, 3] = t[:2, 3]
    flat[:3, :3] = Rotation.from_rotvec([0., 0., yaw(t)]).as_matrix()
    return flat


def inverse(t):
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -out[:3, :3] @ t[:3, 3]
    return out


def glim_base(odom_imu, imu_base, velocity_world, gyro_imu):
    # Pinned GLIM publishes IMU velocity in odom axes. Shift to the base
    # origin before rotating the velocity into the yaw-only navigation frame.
    base = odom_imu @ imu_base
    rot = odom_imu[:3, :3]
    lever = rot @ imu_base[:3, 3]
    omega = rot @ gyro_imu
    nav_world = planar(base)[:3, :3].T
    return base, nav_world @ (velocity_world + np.cross(omega, lever)), nav_world @ omega


def covariance(diag):
    return np.diag([diag[0], diag[1], 1e6, 1e6, 1e6, diag[2]]).ravel().tolist()


def fresh(stamp, now, cfg):
    return (now > 0 and stamp > 0 and
            -cfg['future_tolerance'] * 1e9 <= now-stamp <= cfg['max_age'] * 1e9)


class Gate:
    def __init__(self, cfg):
        self.cfg = cfg
        self.last = {}

    def accept(self, key, stamp, now):
        if stamp <= self.last.get(key, 0) or not fresh(stamp, now, self.cfg):
            raise ValueError(f'{key} stale, future, zero or non-increasing timestamp')
        self.last[key] = stamp

    def ready(self, now):
        required = {'glim': ['glim'], 'wheel': ['wheel'], 'ekf': ['glim', 'wheel']}
        return all(fresh(self.last.get(k, 0), now, self.cfg) for k in required[self.cfg['mode']])


class MapAlignment:
    """Pair GLIM corrections and local poses at measurement time, never at receipt."""
    def __init__(self, gap):
        self.limit = round(gap * 1e9)
        self.local = deque(maxlen=512)
        self.pending = {}
        self.last = 0

    def add(self, stamp, kind, transform):
        if stamp > self.last:
            self.pending.setdefault(stamp, {})[kind] = transform
            if len(self.pending) > 128:
                del self.pending[min(self.pending)]

    def interpolate(self, stamp):
        prev = None
        for t, pose in self.local:
            if t == stamp:
                return pose
            if t > stamp:
                if prev is None or t-prev[0] > self.limit:
                    return None
                f = (stamp-prev[0])/(t-prev[0])
                a = prev[1]
                delta = Rotation.from_matrix(a[:3, :3].T @ pose[:3, :3]).as_rotvec()
                out = np.eye(4)
                out[:3, :3] = a[:3, :3] @ Rotation.from_rotvec(f * delta).as_matrix()
                out[:3, 3] = a[:3, 3] + f*(pose[:3, 3]-a[:3, 3])
                return out
            prev = t, pose
        return None

    def resolve(self, now, cfg):
        for stamp in sorted(self.pending):
            pair = self.pending[stamp]
            if stamp <= self.last or not fresh(stamp, now, cfg):
                del self.pending[stamp]
                continue
            if 'global' not in pair or 'base' not in pair:
                continue
            local = self.interpolate(stamp)
            if local is None:
                continue
            self.last = stamp
            del self.pending[stamp]
            yield stamp, pair['global'] @ pair['base'] @ inverse(local)
