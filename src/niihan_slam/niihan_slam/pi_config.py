"""Validate the Pi host contract before constructing any ROS processes."""
from pathlib import Path
import re

import yaml

from niihan_bringup.timing_config import UniqueLoader
from .tuning import load_tuning, ros, validate

# Canonical endpoints in the existing nodes, used as remap sources only.
PORTS = {
    'lidar_points': '/niihan/raw/lidar/points',
    'imu': '/niihan/imu/data',
    'processed_cloud': '/niihan/sensors/lidar/points',
    'scan': '/niihan/navigation/scan',
    'glim_odom': '/glim_ros/odom',
    'glim_points': '/glim_ros/points',
    'glim_map': '/glim_ros/map',
    'wheel_odom': '/niihan/wheel/odom',
    'fusion_glim': '/niihan/fusion/glim',
    'fusion_wheel': '/niihan/fusion/wheel',
    'filtered': '/odometry/filtered',
    'drive_healthy': '/niihan/drive/healthy',
    'safety_permitted': '/niihan/safety/drive_permitted',
    'cliff_status': '/cliff/status',
    'battery': '/niihan/battery/state',
    'gnss_map_pose': '/niihan/gnss/map_pose',
    'gnss_fix': '/niihan/gnss/fix',
    'gnss_quality': '/niihan/gnss/quality',
    'gnss_metrics': '/niihan/gnss/metrics',
    'gnss_alignment': '/niihan/gnss/alignment',
    'gnss_status': '/niihan/gnss/status',
    'cliff_scan': '/cliff_scan',
}
PROTECTED = {
    'lio_tf': '/niihan/lio/tf',
    'odom': '/odom',
    'map': '/map',
    'map_cloud': '/niihan/slam/map_cloud',
    'slam_status': '/niihan/slam/status',
    'health': '/niihan/health',
    'motion_permitted': '/niihan/motion_permitted',
    'estop': '/niihan/e_stop',
    'control_permitted': '/niihan/api/control_permitted',
    'motion_intent': '/niihan/api/motion_intent',
    'speed_policy': '/niihan/api/speed_policy',
    'cmd_manual': '/niihan/cmd_vel/manual',
    'cmd_recovery': '/niihan/cmd_vel/recovery',
    'cmd_nav': '/cmd_vel_smoothed',
    'cmd_selected': '/niihan/cmd_vel/selected',
    'cmd_safe': '/niihan/cmd_vel/safe',
    'drive_command': '/niihan/drive/cmd_vel',
    'preview_command': '/niihan/preview/drive/cmd_vel',
    'guard_status': '/motion_gateway/guard_status',
    'initial_pose': '/initialpose',
    'geofence_mask': '/niihan/geofence_mask',
    'geofence_filter_info': '/niihan/geofence_filter_info',
    'collision_state': '/niihan/collision_state',
    'trial_status': '/niihan/trial/status',
}
FIXED = {
    'sensor_adapter': dict(gravity_aligned_height=True, scan_frame='base_nav', relay_camera=False),
    'niihan_dashboard_node': dict(global_frame='map', robot_base_frame='base_footprint'),
}
NODES = {
    'measurements_verified': bool,
    'sensor_adapter': ros(gravity_aligned_height=bool, scan_frame=str, relay_camera=bool),
    'health_supervisor': ros(sensor_timeout=(.1, 1.), require_gnss=bool),
    'command_arbiter': ros(watchdog_timeout=(.1, .5)),
    'motion_gateway': ros(max_linear_speed=(.001, .30), max_angular_speed=(.001, .60),
                          speed_zone_margin_m=(.5, 5.), timing_diagnostics=bool),
    'slam_map_bridge': ros(resolution=(.05, .2), minimum_free_bytes=int),
    'niihan_dashboard_node': ros(global_frame=str, robot_base_frame=str,
                                 pose_max_age=(.05, 1.), pose_future_tolerance=(0., .1),
                                 pose_freeze_timeout=(.1, 3.),
                                 goal_verify_position_tolerance=(.01, .25),
                                 arrival_dwell_seconds=(1., 60.)),
}


def read_yaml(path, schema):
    try:
        return validate(path.name, yaml.load(path.read_text(), Loader=UniqueLoader), schema)
    except (OSError, ValueError, yaml.YAMLError, OverflowError) as exc:
        raise ValueError(f'Invalid configuration {path}: {exc}') from exc


def read_topics(path):
    schema = {'topics': dict.fromkeys([*PORTS, *PROTECTED], str)}
    topics = read_yaml(path, schema)['topics']
    used = {}
    reserved = {'/clock', '/tf', '/tf_static', '/rosout', '/parameter_events',
                '/robot_description', '/joint_states', '/glim_ros/odom_corrected',
                '/niihan/fusion/unused_tf',
                '/glim_ros/odom_scanend', '/niihan/localizer/status',
                '/niihan/sensors/panoramic/front/image_raw', '/scan'}
    for key, value in topics.items():
        if key in PROTECTED and value != PROTECTED[key]:
            raise ValueError(f'{path}: protected {key} must equal {PROTECTED[key]}')
        if value in used:
            raise ValueError(f'{path}: {key} conflicts with {used[value]} on {value}')
        used[value] = key
        if key not in PORTS or value == PORTS[key]:
            continue
        if (not re.fullmatch(r'(/[a-zA-Z_][a-zA-Z_0-9]*)+', value)
                or '__' in value or 'cmd_vel' in value or (value in reserved and not (key == 'scan' and value == '/scan'))
                or value in PORTS.values() or value in PROTECTED.values()
                # The API namespace includes the commissioning and source authorization channels.
                or value.startswith(('/niihan/api/', '/niihan/zones/', '/motion_gateway/', '/glim_ros/'))):
            raise ValueError(f'{path}: invalid or reserved topic {key}={value}')
    return topics


def read_nodes(path):
    settings = read_yaml(path, NODES)
    if not settings.pop('measurements_verified'):
        raise ValueError(f'{path}: measurements_verified is false. Verify hardware calibration first')
    nodes = {key: value['ros__parameters'] for key, value in settings.items()}
    for key, fields in FIXED.items():
        for name, value in fields.items():
            if nodes[key][name] != value:
                raise ValueError(f'{path}: {key}.{name} must equal {value}')
    if not 2**30 <= nodes['slam_map_bridge']['minimum_free_bytes'] < 2**63:
        raise ValueError(f'{path}: minimum_free_bytes must reserve at least 1 GiB and fit int64')
    return nodes


def load_pi(root, nav_base=None):
    root = Path(root)
    topics = read_topics(root/'topics.yaml')
    nodes = read_nodes(root/'ros_nodes.yaml')
    identity = root/'site_identity.txt'
    manifest = identity.read_text().strip()
    if not manifest or manifest.startswith('UNVERIFIED') or 'NOT hardware calibrated' in manifest:
        raise ValueError(f'{identity}: replace the reference site identity with a calibration manifest')
    nav = root/'nav2/nav2.yaml'
    if (root/'tuning/nav2_params.yaml').exists():
        raise ValueError(f'{root}: duplicate Nav2 file. Migrate tuning/nav2_params.yaml to nav2/nav2.yaml')
    tuning = load_tuning(root/'tuning', False, topics['lidar_points'], topics['scan'], nav,
                         pi_topics=topics, nav_base=nav_base)
    return topics, nodes, tuning


def remaps(topics):
    # Raw cloud goes directly into GLIM, sensor_adapter and saved_localizer.
    # Nav2 receives the scan and cliff scan by parameter rewrite.
    return [(source, topics[key]) for key, source in PORTS.items()
            if key not in ('lidar_points', 'scan', 'cliff_scan') and source != topics[key]]
