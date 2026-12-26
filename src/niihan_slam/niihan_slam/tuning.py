"""Startup-only profiles. Only allowlisted parameters can reach the ROS graph."""
import json
import math
from pathlib import Path
import re

import yaml
from niihan_bringup.timing_config import UniqueLoader, number

GLIM_INPUT = '/niihan/fusion/glim'
WHEEL_INPUT = '/niihan/fusion/wheel'
STATE = 'x y z roll pitch yaw vx vy vz vroll vpitch vyaw ax ay az'.split()
PROFILE = {
    'odometry': dict(mode=str, glim_topic=str, wheel_topic=str, filtered_topic=str,
                     max_age=(.05, 1.), future_tolerance=(0., .05),
                     imu_tolerance=(.001, .2), max_interpolation_gap=(.02, .5)),
    'ekf': dict(frequency=(5., 100.), sensor_timeout=(.01, 1.),
                glim_fields={'x', 'y', 'yaw'}, wheel_fields={'vx', 'vyaw'},
                glim_pose_variance=3, glim_twist_variance=3, wheel_pose_variance=3,
                wheel_twist_variance=3, process_noise_diagonal=15),
    'sensor_params': dict(min_height=(-1., 1.), max_height=(.1, 5.),
                          imu_topic=str, cloud_topic=str),
    'robot_params': dict(rear_x=(-3., -.01), front_x=(.01, 3.),
                         right_y=(-3., -.01), left_y=(.01, 3.)),
}


def ros(**params):
    return {'ros__parameters': params}


def costmap():
    return ros(inflation_layer=dict(inflation_radius=(.05, 5.), cost_scaling_factor=(.1, 30.)),
               update_frequency=(.1, 30.), publish_frequency=(.1, 30.))


PROFILE['nav2_params'] = dict(
    controller_server=ros(FollowPath=dict(
        desired_linear_vel=(.05, .30), rotate_to_heading_angular_vel=(.01, .60),
        lookahead_dist=(.05, 5.), min_lookahead_dist=(.05, 5.),
        max_lookahead_dist=(.05, 5.), lookahead_time=(.1, 10.),
        use_velocity_scaled_lookahead_dist=bool)),
    planner_server=ros(GridBased=dict(tolerance=(0., 1.), cost_travel_multiplier=(.1, 10.),
                                     max_planning_time=(.01, 10.))),
    local_costmap=dict(local_costmap=costmap()), global_costmap=dict(global_costmap=costmap()),
    velocity_smoother=ros(max_velocity=[1., 0., 1.], min_velocity=[-1., 0., -1.],
                          max_accel=[1.5, 0., 3.2], max_decel=[-2.5, 0., -3.2]))


def validate(key, value, spec):
    if isinstance(spec, dict):
        if type(value) is not dict or value.keys() != spec.keys():
            raise ValueError(f'{key} requires exactly {sorted(spec)}')
        return {k: validate(f'{key}.{k}', value[k], s) for k, s in spec.items()}
    if isinstance(spec, tuple):
        return number(key, value, *spec)
    if isinstance(spec, set):
        if (type(value) is not list or not value or any(type(x) is not str for x in value)
                or len(set(value)) != len(value) or not set(value) <= spec):
            raise ValueError(f'{key} requires distinct fields from {sorted(spec)}')
    elif isinstance(spec, int):
        if type(value) is not list or len(value) != spec:
            raise ValueError(f'{key} requires {spec} positive diagonal entries')
        return [number(key, x, 1e-8, 1e4) for x in value]
    elif isinstance(spec, list):
        if type(value) is not list or len(value) != 3:
            raise ValueError(f'{key} requires [x, 0, yaw]')
        values = [number(key, x, min(0., limit), max(0., limit))
                  for x, limit in zip(value, spec)]
        if not key.endswith('min_velocity') and (not values[0] or not values[2]):
            raise ValueError(f'{key} cannot have zero forward or yaw limits')
        return values
    elif type(value) is not spec:
        raise ValueError(f'{key} must be {spec.__name__}')
    return value


def extract_nav(key, supplied, factory, allowed):
    """Project a complete Nav2 file onto the same guarded schema as the overlay."""
    if allowed is not None and not isinstance(allowed, dict):
        return supplied
    if isinstance(factory, dict):
        if type(supplied) is not dict or supplied.keys() != factory.keys():
            raise ValueError(f'{key}: full profile must match the packaged Jazzy structure')
        selected = {}
        for name, value in factory.items():
            spec = (allowed or {}).get(name)
            field = extract_nav(f'{key}.{name}', supplied[name], value, spec)
            if spec is not None:
                selected[name] = field
        return selected
    if isinstance(factory, list):
        if type(supplied) is not list or len(supplied) != len(factory):
            raise ValueError(f'{key}: protected list changed')
        for i, value in enumerate(factory):
            extract_nav(f'{key}[{i}]', supplied[i], value, None)
    elif type(supplied) is not type(factory) or supplied != factory:
        raise ValueError(f'{key}: protected field must match the packaged Jazzy profile')


def load_tuning(root, sim, cloud, scan, nav_file='', *, pi_topics=None, nav_base=None):
    result = {}
    for name, schema in PROFILE.items():
        path = Path(nav_file) if name == 'nav2_params' and nav_file else Path(root)/(name+'.yaml')
        try:
            data = yaml.load(path.read_text(), Loader=UniqueLoader)
            if (name == 'nav2_params' and nav_base is not None and type(data) is dict
                    and data.keys() != schema.keys()):
                factory = yaml.load(Path(nav_base).read_text(), Loader=UniqueLoader)
                data = extract_nav(name, data, factory, schema)
                print(f'{path}: validated full Nav2 profile. Only tuning fields are imported. '
                      'Launch owns clock, frame and topic routing, BTs, wait-only recovery, '
                      'unknown-space policy, collision chain, footprint and derived inflation.', flush=True)
            if pi_topics is not None and name in ('odometry', 'sensor_params'):
                wiring = (dict(glim_topic='glim_odom', wheel_topic='wheel_odom',
                               filtered_topic='filtered') if name == 'odometry'
                          else dict(imu_topic='imu', cloud_topic='lidar_points'))
                if not isinstance(data, dict) or data.keys() & wiring.keys():
                    raise ValueError('Move topic keys to topics.yaml using the Pi migration tool')
                data.update({key: pi_topics[port] for key, port in wiring.items()})
            result[name] = validate(name, data, schema)
        except (OSError, ValueError, yaml.YAMLError, OverflowError) as exc:
            raise ValueError(f'Invalid configuration {path}: {exc}') from exc
    od, ek, sensors = (result[k] for k in ('odometry', 'ekf', 'sensor_params'))
    if od['mode'] not in ('glim', 'wheel', 'ekf'):
        raise ValueError('odometry.mode must be glim, wheel or ekf')
    if not 1 / ek['frequency'] <= ek['sensor_timeout'] <= od['max_age']:
        raise ValueError('Require EKF period <= sensor_timeout <= odometry.max_age')
    if sensors['min_height'] >= sensors['max_height']:
        raise ValueError('sensor_params.min_height must be below max_height')
    sensors['cloud_topic'] = sensors['cloud_topic'] or cloud
    topics = [od['glim_topic'], od['wheel_topic'], od['filtered_topic'],
              sensors['imu_topic'], sensors['cloud_topic'], scan]
    reserved = {'/odom', '/map', '/tf', '/tf_static', '/clock', GLIM_INPUT, WHEEL_INPUT,
                '/niihan/lio/tf', '/niihan/sensors/lidar/points', '/glim_ros/points',
                '/glim_ros/map', '/glim_ros/odom_corrected', '/glim_ros/odom_scanend'}
    if (len(set(topics)) != len(topics) or reserved.intersection(topics)
            or any(not re.fullmatch(r'(/[a-zA-Z_][a-zA-Z_0-9]*)+', t) or 'cmd_vel' in t
                   or '__' in t for t in topics)):
        raise ValueError(f'Topics must be absolute, distinct and unreserved: {topics}')
    defaults = ['/glim_ros/odom', '/niihan/wheel/odom', '/odometry/filtered',
                '/niihan/imu/data', '/niihan/raw/lidar/points', '/scan']
    if any(t in defaults and t != expected for t, expected in zip(topics, defaults)):
        raise ValueError('Do not repurpose another stream’s default topic')
    if sim and (od['wheel_topic'] != '/niihan/wheel/odom' or sensors['imu_topic'] != '/niihan/imu/data'):
        raise ValueError('Simulation relay and independent gateway require the original raw wheel/IMU topics')
    nav = result['nav2_params']
    ctrl = nav['controller_server']['ros__parameters']['FollowPath']
    limits = nav['velocity_smoother']['ros__parameters']['max_velocity']
    if not ctrl['min_lookahead_dist'] <= ctrl['lookahead_dist'] <= ctrl['max_lookahead_dist']:
        raise ValueError('FollowPath requires min <= lookahead_dist <= max')
    if ctrl['desired_linear_vel'] > limits[0] or ctrl['rotate_to_heading_angular_vel'] > limits[2]:
        raise ValueError('FollowPath speeds exceed velocity_smoother.max_velocity')
    for name in ('local_costmap', 'global_costmap'):
        params = nav[name][name]['ros__parameters']
        if params['publish_frequency'] > params['update_frequency']:
            raise ValueError(f'{name} publish_frequency exceeds update_frequency')
    return result


def apply_nav(params, tuning):
    def merge(target, changes):
        for key, value in changes.items():
            if isinstance(value, dict):
                merge(target[key], value)
            else:
                target[key] = value
    merge(params, tuning['nav2_params'])
    r = tuning['robot_params']
    a, b, c, d = (r[k] for k in ('rear_x', 'front_x', 'right_y', 'left_y'))
    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters']['footprint'] = json.dumps([[a, c], [a, d], [b, d], [b, c]])
    local = params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
    params['controller_server']['ros__parameters']['FollowPath']['inflation_cost_scaling_factor'] = local['cost_scaling_factor']


def ekf_parameters(ek):
    diag = ek['process_noise_diagonal']
    return dict(
        frequency=ek['frequency'], sensor_timeout=ek['sensor_timeout'], two_d_mode=True,
        map_frame='map', world_frame='odom', odom_frame='odom', base_link_frame='base_nav',
        publish_tf=False, publish_acceleration=False, print_diagnostics=True,
        predict_to_current_time=True, smooth_lagged_data=True, history_length=2.0,
        odom0=GLIM_INPUT, odom1=WHEEL_INPUT, odom0_queue_size=50, odom1_queue_size=100,
        odom0_config=[k in ek['glim_fields'] for k in STATE],
        odom1_config=[k in ek['wheel_fields'] for k in STATE],
        process_noise_covariance=[diag[i] if i == j else 0. for i in range(15) for j in range(15)])


def check_glim(directory, mapping):
    root = Path(directory)
    try:
        index = json.loads((root/'config.json').read_text())['global']
        keys = {'config_path', 'config_ros', 'config_sensors', 'config_logging', 'config_viewer',
                'config_preprocess', 'config_odometry', 'config_sub_mapping', 'config_global_mapping'}
        if set(index) != keys or index['config_path'] != '':
            raise ValueError('Use the packaged GLIM config.json layout and relative paths')
        files = {}
        for key, filename in index.items():
            if key == 'config_path' and filename == '':
                continue
            if not re.fullmatch(r'config_\w+\.json', filename):
                raise ValueError(f'Invalid GLIM file {filename}')
            files[key] = json.loads((root/filename).read_text())
        if index['config_ros'] != 'config_ros.json' or index['config_sensors'] != 'config_sensors.json':
            raise ValueError('Use config_ros.json and config_sensors.json')
        for key, section, library in (
                ('config_odometry', 'odometry_estimation', 'libodometry_estimation_cpu.so'),
                ('config_sub_mapping', 'sub_mapping', 'libsub_mapping.so'),
                ('config_global_mapping', 'global_mapping', 'libglobal_mapping.so')):
            if files[key][section]['so_name'] != library:
                raise ValueError(f'{key} requires {library}')
        ros = files['config_ros']['glim_ros']
        required = dict(imu_frame_id='imu_link', lidar_frame_id='unitree_l2_link',
                        base_frame_id='base_footprint', odom_frame_id='odom', map_frame_id='map',
                        publish_imu2lidar=False, extension_modules=['librviz_viewer.so'])
        for k, v in required.items():
            if ros.get(k) != v:
                raise ValueError(f'GLIM requires {k}={v}')
        if mapping and not all(ros[k] is True for k in ('enable_global_mapping', 'enable_local_mapping')):
            raise ValueError('Mapping requires GLIM local and global mapping')
        for key in ('imu_time_offset', 'points_time_offset'):
            number(key, ros[key], -1., 1.)
        for key in ('acc_scale', 'ang_scale'):
            number(key, ros[key], 1e-6, 100.)
        number('tf_time_offset', ros['tf_time_offset'], 0., .2)
        mount = files['config_sensors']['sensors']['T_lidar_imu']
        if (len(mount) != 7 or not all(type(x) in (float, int) and math.isfinite(x) for x in mount)
                or abs(math.hypot(*mount[3:])-1.) > 1e-3):
            raise ValueError('T_lidar_imu must contain metres and a unit quaternion [x,y,z,w]')
        return mount
    except (ValueError, OSError, TypeError, KeyError, AttributeError) as exc:
        raise ValueError(f'Invalid GLIM calibration in {root}: {exc}') from exc
