"""Use real project profiles, map identity checks and launch builder with inert actions."""
import hashlib
import json
from pathlib import Path
import runpy
import shutil
import sys
from types import SimpleNamespace as NS
import uuid

import numpy as np
import pytest
import yaml

from niihan_slam.map_store import environment_directory, checkpoint
from niihan_slam.tuning import load_tuning, apply_nav, ekf_parameters, check_glim

ROOT = Path(__file__).resolve().parents[2]
SLAM = ROOT/'src/niihan_slam'
GLIM = SLAM/'config'
NAV = GLIM/'nav2_dynamic_avoidance_jazzy.yaml'


@pytest.fixture
def folder(tmp_path):
    return shutil.copytree(SLAM/'tuning', tmp_path/'tuning')


def edit(path, keys, value):
    data = yaml.safe_load(path.read_text())
    target = data
    for key in keys[:-1]:
        target = target[key]
    target[keys[-1]] = value
    path.write_text(yaml.safe_dump(data))


def load(folder):
    return load_tuning(folder, False, '/cloud', '/scan')


def test_profiles_preserve_default_nav(folder):
    for name in ('nav2_3d_jazzy.yaml', NAV.name):
        baseline = yaml.safe_load((GLIM/name).read_text())
        updated = yaml.safe_load((GLIM/name).read_text())
        apply_nav(updated, load(folder))
        assert updated == baseline


@pytest.mark.parametrize('file,key,value', [
    ('odometry', 'mode', 'both'), ('odometry', 'wheel_topic', '/odom'),
    ('odometry', 'glim_topic', '/niihan/wheel/odom'),
    ('odometry', 'filtered_topic', '/niihan/fusion/glim'),
    ('odometry', 'wheel_topic', 'relative'), ('odometry', 'max_age', 10),
    ('sensor_params', 'cloud_topic', '/niihan/sensors/lidar/points'),
    ('sensor_params', 'min_height', 2.), ('robot_params', 'front_x', float('nan')),
    ('robot_params', 'drive_enabled', True), ('ekf', 'frequency', False),
    ('ekf', 'wheel_fields', ['x', 'yaw']), ('ekf', 'glim_fields', ['vx']),
    ('ekf', 'wheel_twist_variance', [0., .1, .2]),
    ('ekf', 'process_noise_diagonal', [1.]), ('ekf', 'publish_tf', True),
    ('nav2_params', 'collision_monitor', {}),
    ('nav2_params', 'controller_server.ros__parameters.FollowPath.plugin', 'other'),
    ('nav2_params', 'controller_server.ros__parameters.FollowPath.desired_linear_vel', .9),
    ('nav2_params', 'controller_server.ros__parameters.FollowPath.lookahead_dist', .01),
    ('nav2_params', 'velocity_smoother.ros__parameters.max_velocity', [.1, 0., 1.]),
    ('nav2_params', 'velocity_smoother.ros__parameters.max_decel', [1., 0., -1.]),
])
def test_bad_tuning(folder, file, key, value):
    edit(folder/(file+'.yaml'), key.split('.'), value)
    with pytest.raises(ValueError):
        load(folder)


def test_missing_duplicate_or_bad_file(folder):
    path = folder/'odometry.yaml'
    path.write_text(path.read_text()+'\nmode: wheel\n')
    for content in (path.read_text(), 'bad: [', None):
        if content is None:
            path.unlink()
        else:
            path.write_text(content)
        with pytest.raises(ValueError, match='odometry.yaml'):
            load(folder)


def test_ekf_dimensions_and_selection(folder):
    edit(folder/'ekf.yaml', ['wheel_fields'], ['vx'])
    edit(folder/'ekf.yaml', ['frequency'], 25)
    p = ekf_parameters(load(folder)['ekf'])
    assert p['frequency'] == 25. and p['two_d_mode'] and not p['publish_tf']
    assert np.flatnonzero(p['odom0_config']).tolist() == [0, 1, 5]
    assert np.flatnonzero(p['odom1_config']).tolist() == [6]
    assert 'imu0' not in p and p['odom0'] != p['odom1']
    assert np.all(np.linalg.eigvalsh(np.reshape(p['process_noise_covariance'], (15, 15))) > 0)


def test_glim_contract(tmp_path):
    root = shutil.copytree(GLIM, tmp_path/'glim')
    assert len(check_glim(root, True)) == 7
    for file, section, key, value in [
        ('ros', 'glim_ros', 'extension_modules', []),
        ('ros', 'glim_ros', 'publish_imu2lidar', True),
        ('ros', 'glim_ros', 'odom_frame_id', 'map'),
        ('sensors', 'sensors', 'T_lidar_imu', [0.]*7),
    ]:
        path = root/f'config_{file}.json'
        data = json.loads(path.read_text())
        data[section][key] = value
        path.write_text(json.dumps(data))
        with pytest.raises(ValueError, match='GLIM'):
            check_glim(root, True)
        shutil.copy(GLIM/path.name, path)


def builder(monkeypatch):
    def action(*args, **kwargs):
        return NS(args=args, **kwargs)
    fake = {
        'ament_index_python.packages': NS(get_package_share_directory=lambda name: str(ROOT/'src'/name)),
        'launch': NS(LaunchDescription=action),
        'launch.actions': NS(**{k: action for k in ('DeclareLaunchArgument', 'IncludeLaunchDescription',
                                                     'OpaqueFunction', 'RegisterEventHandler')}),
        'launch.event_handlers': NS(OnShutdown=action),
        'launch.launch_description_sources': NS(PythonLaunchDescriptionSource=action),
        'launch.substitutions': NS(LaunchConfiguration=lambda k: NS(perform=lambda c: c[k])),
        'launch_ros.actions': NS(Node=action),
    }
    for k, v in fake.items():
        monkeypatch.setitem(sys.modules, k, v)
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    monkeypatch.setenv('NIIHAN_API_SECURITY_CONFIG', 'digest')
    monkeypatch.setenv('NIIHAN_API_STATE_DIR', 'state')
    return runpy.run_path(str(SLAM/'launch/navigation_preview.launch.py'))


@pytest.mark.parametrize('mode', ['glim', 'wheel', 'ekf'])
@pytest.mark.parametrize('saved', [True, False])
@pytest.mark.parametrize('sim', [True, False])
def test_launch_matrix(monkeypatch, folder, mode, saved, sim):
    api = builder(monkeypatch)
    args = {a.args[0]: a.default_value for a in api['generate_launch_description']().args[0]
            if hasattr(a, 'default_value')}
    site = folder.parent/'site'
    site.write_text('fixture identity')
    maps = folder.parent/'maps'
    directory = environment_directory(maps, 'fixture', site)
    if saved:
        checkpoint(directory, grid=np.zeros((4, 4)), points=np.ones((4, 3)), resolution=.1,
                   origin=0., ground_z=0., environment_id='fixture', map_id=str(uuid.uuid4()),
                   site_identity_sha256=hashlib.sha256(site.read_bytes()).hexdigest())
    args.update(glim_config_dir=str(GLIM), site_identity_file=str(site), mode='auto',
                dashboard='true', industrial_mode='true', map_directory=str(maps),
                use_sim_time=str(sim).lower(), environment_id='fixture', tuning_dir=str(folder))
    edit(folder/'odometry.yaml', ['mode'], mode)
    if not sim:
        edit(folder/'odometry.yaml', ['wheel_topic'], '/encoders/raw')
    edit(folder/'robot_params.yaml', ['front_x'], .41)
    edit(folder/'sensor_params.yaml', ['min_height'], .11)
    nav_file = folder.parent/'custom.yaml'
    shutil.copy(folder/'nav2_params.yaml', nav_file)
    edit(nav_file, ['controller_server', 'ros__parameters', 'FollowPath', 'desired_linear_vel'], .14)
    args.update(nav2_config=str(nav_file))
    actions = api['stack'](args)
    nodes = {a.name: a for a in actions if hasattr(a, 'name')}
    root = Path(nodes['glim_ros'].parameters[1]['config_path']).parent
    try:
        assert ('local_ekf' in nodes) == (mode == 'ekf')
        assert ('saved_map_localizer' in nodes) == saved
        router = nodes['lio_tf_filter'].parameters[1]
        assert router['mapping'] != saved and router['mode'] == mode
        if mode == 'ekf':
            assert not nodes['local_ekf'].parameters[1]['publish_tf']
        if not sim:
            for n in ('motion_gateway', 'health_supervisor', 'lio_tf_filter'):
                assert ('/niihan/wheel/odom', '/encoders/raw') in nodes[n].remappings
        assert nodes['motion_gateway'].parameters[1]['drive_enabled'] is False
        assert nodes['sensor_adapter'].parameters[1]['min_height'] == .11
        assert ('/tf', '/niihan/lio/tf') in nodes['glim_ros'].remappings
        ros = json.loads((root/'glim/config_ros.json').read_text())['glim_ros']
        assert ros['tf_time_offset'] == 0 and ros['enable_global_mapping'] != saved
        assert ros['map_frame_id'] == ('lio_map' if saved else 'map')
        config = yaml.safe_load((root/'nav2.yaml').read_text())
        assert config['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'] == .14
        assert config['behavior_server']['ros__parameters']['behavior_plugins'] == ['wait']
        assert not config['planner_server']['ros__parameters']['GridBased']['allow_unknown']
        assert config['bt_navigator']['ros__parameters']['odom_topic'] == '/odom'
        cm = config['collision_monitor']['ros__parameters']
        assert cm['cmd_vel_out_topic'] == '/niihan/cmd_vel/safe'
        assert cm['cmd_vel_in_topic'] == '/niihan/cmd_vel/selected'
        for name in ('local_costmap', 'global_costmap'):
            assert '0.41' in config[name][name]['ros__parameters']['footprint']
    finally:
        shutil.rmtree(root)
