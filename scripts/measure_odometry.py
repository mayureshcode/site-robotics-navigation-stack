#!/usr/bin/env python3
"""Read-only graph probe. Run after localization converges in a sourced preview."""
import argparse
import json
import math
import time

import numpy as np


def relative(rows):
    x, y, heading = rows.T
    c, s = math.cos(heading[0]), math.sin(heading[0])
    dx, dy = x-x[0], y-y[0]
    return np.column_stack([dx*c+dy*s, dy*c-dx*s, np.unwrap(heading)-heading[0]])


def metrics(samples, truth):
    t, age, x, y, heading = np.asarray(samples).T
    if len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError('need multiple strictly increasing /odom samples')
    out = dict(samples=len(t), hz=(len(t)-1)/(t[-1]-t[0]), max_gap_s=max(np.diff(t)),
               age_ms_p50_p95=np.percentile(age*1000, [50, 95]).tolist(),
               endpoint_displacement_m=math.hypot(x[-1]-x[0], y[-1]-y[0]))
    if truth:
        gt, gx, gy, gyaw = np.asarray(truth).T
        if len(gt) < 2 or np.any(np.diff(gt) <= 0) or max(np.diff(gt)) > .25:
            raise ValueError('invalid or discontinuous ground truth')
        valid = (t >= gt[0]) & (t <= gt[-1])
        if valid.sum() < 2:
            raise ValueError('no overlapping ground truth')
        target = np.column_stack([np.interp(t[valid], gt, v) for v in (gx, gy, np.unwrap(gyaw))])
        diff = relative(np.column_stack([x, y, heading])[valid])-relative(target)
        distances = np.linalg.norm(diff[:, :2], axis=1)
        angles = np.degrees(np.arctan2(np.sin(diff[:, 2]), np.cos(diff[:, 2])))
        out.update(xy_rmse_m=np.sqrt(np.mean(distances**2)), final_error_m=distances[-1],
                   yaw_rmse_deg=np.sqrt(np.mean(angles**2)), compared=int(valid.sum()))
    return out


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from rclpy.utilities import remove_ros_args
    rclpy.init()
    node = rclpy.create_node('read_only_odometry_probe')
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--seconds', type=float, default=30., help='wall seconds')
    args.add_argument('--truth', help='Gazebo ground truth topic at the same base origin')
    args.add_argument('--saved', action='store_true')
    args.add_argument('--baseline', action='store_true', help='expect the pre-upgrade Map Bridge publisher')
    opts = args.parse_args(remove_ros_args()[1:])
    samples, truth = [], []
    edges = {}
    expected = {('odom', 'base_nav'), ('odom', 'base_footprint'), ('map', 'odom')}
    failures = set()

    def collect(msg, target, public):
        now = node.get_clock().now().nanoseconds
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if public and (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_nav'):
            failures.add('unexpected /odom frames')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        target.append([stamp/1e9] + ([(now-stamp)/1e9] if public else []) + [p.x, p.y, angle])

    # Jazzy rclpy has no per-message publisher GID. Check parents, monotonic
    # stamps and expected graph endpoints separately. Never infer a TF GID.
    def track(msg, static):
        for tr in msg.transforms:
            edge = tr.header.frame_id, tr.child_frame_id
            if edge in expected:
                stamp = Time.from_msg(tr.header.stamp).nanoseconds
                if static or stamp <= edges.get(edge, 0):
                    failures.add(f'unexpected static or repeated/reversed TF {edge}')
                edges[edge] = stamp
            elif tr.child_frame_id in ('base_nav', 'base_footprint', 'odom'):
                failures.add(f'conflicting TF parent {edge}')

    node.create_subscription(Odometry, '/odom', lambda msg: collect(msg, samples, True), 50)
    if opts.truth:
        node.create_subscription(Odometry, opts.truth, lambda msg: collect(msg, truth, False),
                                 qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', lambda msg: track(msg, False), 100)
    node.create_subscription(TFMessage, '/tf_static', lambda msg: track(msg, True),
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    until = time.monotonic()+opts.seconds
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.05)
    publishers = node.get_publishers_info_by_topic('/odom')
    expected_node = 'slam_map_bridge' if opts.baseline else 'lio_tf_filter'
    if [p.node_name for p in publishers] != [expected_node]:
        failures.add(f'expected exactly one public odometry publisher ({expected_node})')
    names = [p.node_name for p in node.get_publishers_info_by_topic('/tf')]
    for edge in sorted(expected):
        owner = 'saved_map_localizer' if opts.saved and edge[0] == 'map' else 'lio_tf_filter'
        if edge not in edges or names.count(owner) != 1:
            failures.add(f'{edge} or expected TF publisher {owner} missing/duplicated')
    print('All /tf publishers', sorted(names))
    node.destroy_node()
    rclpy.shutdown()
    if len(samples) < 2 or (opts.truth and not truth):
        failures.add('missing odometry or requested ground truth')
    else:
        print(json.dumps(metrics(samples, truth), indent=2, allow_nan=False))
    if failures:
        raise SystemExit('\n'.join(sorted(failures)))


if __name__ == '__main__':
    main()
