"""Pi preflight, launch wiring and upgrade tests without ROS middleware."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import sys
from types import SimpleNamespace
import uuid

import numpy as np
import pytest
import yaml

from niihan_description.robot_model import load_model, validate_model
from niihan_slam.authority import Authorities
from niihan_slam.map_store import checkpoint, environment_directory
from niihan_slam.pi_config import load_pi
from pi_fixture import fixture
from test_tuning import ROOT, SLAM, builder, edit

HOST = runpy.run_path(str(ROOT/'deploy/pi5/prepare_config.py'))


@pytest.fixture
def reference(tmp_path):
    path = tmp_path/'reference_config'
    HOST['bundle'](ROOT, path)
    return path


@pytest.fixture
def site(reference, tmp_path):
    path = tmp_path/'config'
    HOST['install'](reference, path)
    fixture(path, ROOT)
    return path


def raw_model(site):
    mount = json.loads((site/'glim/config_sensors.json').read_text())['sensors']['T_lidar_imu']
    xyz = ' '.join(map(str, mount[:3]))
    links = ['base_footprint', 'base_link', 'unitree_l2_link', 'imu_link']
    xml = '<robot name="synthetic">' + ''.join(f'<link name="{n}"/>' for n in links)
    for child in links[1:]:
        parent = links[0] if child == links[1] else links[1]
        translation = xyz if child == 'imu_link' else '0 0 0'
        xml += (f'<joint name="{child}_joint" type="fixed"><parent link="{parent}"/>'
                f'<child link="{child}"/><origin xyz="{translation}" rpy="0 0 0"/></joint>')
    path = site/'robot/fixture.urdf'
    path.write_text(xml+'</robot>')
    return path, mount


def test_unmeasured_site_fails_closed(reference, site):
    with pytest.raises(ValueError, match='measurements_verified'):
        load_pi(reference)
    assert not list(reference.rglob('*.token')) and not list(reference.rglob('security.json'))
    assert not list(reference.rglob('*.xacro'))
    assert yaml.safe_load((reference/'tuning/odometry.yaml').read_text())['mode'] == 'ekf'
    assert yaml.safe_load((reference/'tuning/robot_params.yaml').read_text())['rear_x'] is None
    (site/'site_identity.txt').write_text('UNVERIFIED')
    with pytest.raises(ValueError, match='site_identity'):
        load_pi(site)


@pytest.mark.parametrize('name,key,value', [
    ('topics', 'topics.imu', '/odom'), ('topics', 'topics.cmd_safe', '/vendor/unsafe'),
    ('topics', 'topics.wheel_odom', '/tf_static'), ('topics', 'topics.glim_map', 'relative'),
    ('topics', 'topics.glim_odom', '/niihan/fusion/glim'),
    ('topics', 'topics.drive_healthy', '/niihan/safety/drive_permitted'),
    ('topics', 'topics.scan', '/cmd_vel'), ('topics', 'topics.filtered', '/niihan/wheel/odom'),
    ('topics', 'topics.cmd_selected', '/niihan/drive/cmd_vel'),
    ('ros_nodes', 'motion_gateway.ros__parameters.drive_enabled', True),
    ('ros_nodes', 'motion_gateway.ros__parameters.max_linear_speed', .31),
    ('ros_nodes', 'motion_gateway.ros__parameters.speed_zone_margin_m', .4),
    ('ros_nodes', 'health_supervisor.ros__parameters.sensor_timeout', 2.),
    ('ros_nodes', 'command_arbiter.ros__parameters.watchdog_timeout', .6),
    ('ros_nodes', 'slam_map_bridge.ros__parameters.minimum_free_bytes', 0),
    ('ros_nodes', 'niihan_dashboard_node.ros__parameters.global_frame', 'odom'),
    ('ros_nodes', 'sensor_adapter.ros__parameters.gravity_aligned_height', False),
    ('ros_nodes', 'measurements_verified', 'false'),
    ('tuning/sensor_params', 'imu_topic', '/overridden'),
    ('tuning/odometry', 'filtered_topic', '/other'),
    ('nav2/nav2', 'collision_monitor', dict()),
])
def test_invalid_host_override(site, name, key, value):
    path = site/(name+'.yaml')
    edit(path, key.split('.'), value)
    with pytest.raises(ValueError, match=path.name):
        load_pi(site)


def test_reject_duplicate_missing_and_malformed(site):
    path = site/'topics.yaml'
    path.write_text(path.read_text()+'  imu: /other\n')
    for data in (path.read_text(), 'topics: {foo: }', 'topics: [', None):
        if data is None:
            path.unlink()
        else:
            path.write_text(data)
        with pytest.raises(ValueError, match='topics.yaml'):
            load_pi(site)


def test_upgrade_preserves_live_state(tmp_path, reference):
    old = tmp_path/'live'
    shutil.copytree(SLAM/'tuning', old/'tuning')
    edit(old/'tuning/odometry.yaml', ['mode'], 'wheel')
    edit(old/'tuning/odometry.yaml', ['wheel_topic'], '/vendor/encoder')
    original = (old/'tuning/odometry.yaml').read_bytes()
    for file in ['security.json', 'glim/config_sensors.json', 'site_identity.txt',
                 'robot/robot_model.urdf.xacro', 'dashboard/site.yaml']:
        path = old/file
        path.parent.mkdir(exist_ok=True)
        path.write_text('existing')
    with pytest.raises(ValueError, match='migrate'):
        HOST['install'](reference, old)
    HOST['install'](reference, old, True)
    before = {p: p.read_bytes() for p in old.rglob('*') if p.is_file()}
    HOST['install'](reference, old)
    assert before == {p: p.read_bytes() for p in old.rglob('*') if p.is_file()}
    assert len([p for p in before.values() if p == b'existing']) == 5
    assert not (old/'glim/config_ros.json').exists()
    assert (tmp_path/'pi5-v1-backup/odometry.yaml').read_bytes() == original
    assert (old/'nav2/nav2.yaml').read_bytes() == (SLAM/'tuning/nav2_params.yaml').read_bytes()
    assert HOST['read'](old/'topics.yaml')['topics']['wheel_odom'] == '/vendor/encoder'
    assert HOST['read'](old/'tuning/odometry.yaml')['mode'] == 'wheel'


def test_conflicting_upgrade_is_refused(reference, tmp_path):
    target = tmp_path/'old'
    shutil.copytree(SLAM/'tuning', target/'tuning')
    (target/'topics.yaml').write_text('existing')
    with pytest.raises(ValueError, match='Conflicting'):
        HOST['install'](reference, target, True)
    assert (target/'topics.yaml').read_text() == 'existing'
    assert (target/'tuning/nav2_params.yaml').exists()


def test_measured_model_and_real_xacro(site):
    path, mount = raw_model(site)
    xml, expected = load_model(path, mount)
    assert len(expected) == 3
    if not shutil.which('xacro'):
        pytest.skip('Xacro CLI unavailable')
    _, edges = load_model(site/'robot/robot_model.urdf.xacro', mount)
    assert edges == expected
    shutil.copyfile(site/'robot/robot_model.urdf.xacro.example', site/'robot/bad.xacro')
    with pytest.raises(ValueError, match='robot_model_urdf'):
        load_model(site/'robot/bad.xacro', mount)
    (site/'robot/bad.xacro').write_text('<robot')
    with pytest.raises(ValueError, match='Xacro expansion failed'):
        load_model(site/'robot/bad.xacro', mount)


def test_bad_models(site):
    path, mount = raw_model(site)
    xml, _ = load_model(path, mount)
    for bad in [xml.replace('base_link', 'base_nav'), xml.replace('fixed', 'continuous'),
                xml.replace('0 0 0', 'nan 0 0'), xml.replace('base_link', 'imu_link'),
                xml.replace('rpy="0 0 0"', ''), xml.replace('imu_link', 'other'),
                xml.replace('</robot>', '<link name="unexpected"/></robot>'),
                xml.replace('<parent link="base_link"/>', '<parent link="base_footprint"/>')]:
        with pytest.raises(ValueError):
            validate_model(bad, mount)
    for extrinsic in ([1., 1., 1., 0., 0., 0., 1.], [*mount[:3], 1., 0., 0., 0.]):
        with pytest.raises(ValueError, match='T_lidar_imu'):
            validate_model(xml, extrinsic)


@pytest.mark.parametrize('mapping', [True, False])
def test_duplicate_tf_and_odom(site, mapping):
    path, mount = raw_model(site)
    _, model = load_model(path, mount)
    guard = Authorities(model, mapping)
    owners = {'/odom': ('lio_tf_filter', ['lio_tf_filter'])}
    guard.check([], owners)
    assert not guard.ready
    for child, (parent, fixed) in model.items():
        guard.observe(parent, child, fixed)
    guard.observe('map', 'odom', False)
    graph = ['lio_tf_filter', 'robot_state_publisher']
    if not mapping:
        graph.append('saved_map_localizer')
    guard.check(graph, owners)
    assert guard.ready
    for edge in [('odom', 'base_link', True), ('base_link', 'imu_link', False),
                 ('base_link', 'base_nav', False), ('base_link', 'map', False)]:
        with pytest.raises(RuntimeError):
            guard.observe(*edge)
    for unexpected in ['driver', 'lio_tf_filter', 'saved_map_localizer']:
        with pytest.raises(RuntimeError):
            guard.check(graph + [unexpected], owners)
    for topic in ['/odom', '/tf_static', '/odometry/filtered']:
        with pytest.raises(RuntimeError, match='Conflicting publishers'):
            guard.check(graph, {topic: ('owner', ['owner', 'driver'])})
        assert not guard.ready



@pytest.mark.parametrize('topic', ['/tf', '/odom', '/tf_static', '/odometry/filtered'])
def test_discovery_metadata_startup(site, topic):
    path, mount = raw_model(site)
    _, model = load_model(path, mount)
    unknown = '_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_'
    clock = [100.]
    guard = Authorities(model, True, clock=lambda: clock[0])
    for child, (parent, fixed) in model.items():
        guard.observe(parent, child, fixed)
    graph = ['lio_tf_filter', 'robot_state_publisher']
    owners = {'/odom': ('lio_tf_filter', ['lio_tf_filter']),
              '/tf_static': ('robot_state_publisher', ['robot_state_publisher']),
              '/odometry/filtered': ('local_ekf', ['local_ekf'])}
    unresolved = graph + [unknown] if topic == '/tf' else graph
    pending = dict(owners)
    if topic != '/tf':
        expected, names = owners[topic]
        pending[topic] = (expected, [unknown])
    guard.check(unresolved, pending)
    assert not guard.ready
    clock[0] += 1.
    guard.check(graph, owners)
    assert guard.ready
    with pytest.raises(RuntimeError, match='Unresolved publisher identities'):
        guard.check(unresolved, pending)
    assert not guard.ready


def test_discovery_timeout_and_known_conflicts(site):
    path, mount = raw_model(site)
    _, model = load_model(path, mount)
    unknown = '_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_'
    clock = [0.]
    guard = Authorities(model, True, clock=lambda: clock[0])
    guard.check(['lio_tf_filter', unknown], {})
    assert not guard.ready
    with pytest.raises(RuntimeError, match='Unexpected or duplicate'):
        guard.check(['lio_tf_filter', 'lio_tf_filter', unknown], {})
    with pytest.raises(RuntimeError, match='Conflicting publishers'):
        guard.check([unknown], {'/odom': ('lio_tf_filter', [unknown, 'driver'])})
    clock[0] += 10.
    with pytest.raises(RuntimeError, match='Unresolved publisher identities'):
        guard.check(['lio_tf_filter', unknown], {})
    assert not guard.ready


def launch_args(monkeypatch, site):
    api = builder(monkeypatch)
    monkeypatch.setattr(sys.modules['launch.actions'], 'Shutdown', lambda **kw: kw, raising=False)
    monkeypatch.setitem(sys.modules, 'launch_ros.parameter_descriptions',
                        SimpleNamespace(ParameterValue=lambda value, **kw: value))
    args = {a.args[0]: a.default_value for a in api['generate_launch_description']().args[0]
            if hasattr(a, 'default_value')}
    args.update(pi_config_dir=str(site), dashboard='true', industrial_mode='true',
                map_directory=str(site.parent/'maps'), environment_id='fixture', mode='auto',
                robot_model_urdf=str(raw_model(site)[0]), tuning_dir='')
    return api, args


@pytest.mark.parametrize('saved', [True, False])
@pytest.mark.parametrize('mode', ['ekf', 'glim', 'wheel'])
def test_pi_launch_and_restart(site, monkeypatch, saved, mode):
    api, args = launch_args(monkeypatch, site)
    identity = site/'site_identity.txt'
    if saved:
        directory = environment_directory(args['map_directory'], 'fixture', identity)
        checkpoint(directory, grid=np.zeros((4, 4)), points=np.ones((4, 3)), resolution=.1,
                   origin=0., ground_z=0., environment_id='fixture', map_id=str(uuid.uuid4()),
                   site_identity_sha256=hashlib.sha256(identity.read_bytes()).hexdigest())
    edit(site/'tuning/odometry.yaml', ['mode'], mode)
    for name in ['imu', 'wheel_odom', 'drive_healthy', 'lidar_points', 'filtered', 'scan',
                 'fusion_glim', 'cliff_scan', 'safety_permitted']:
        edit(site/'topics.yaml', ['topics', name], '/driver/'+name)
    for speed in (.15, .12):
        edit(site/'nav2/nav2.yaml', ['controller_server', 'ros__parameters', 'FollowPath',
                                    'desired_linear_vel'], speed)
        actions = api['stack'](args)
        nodes = {n.name: n for n in actions if hasattr(n, 'name')}
        assert actions[0].name == 'robot_state_publisher'
        assert len([n for n in actions if getattr(n, 'name', '') == 'robot_state_publisher']) == 1
        assert ('saved_map_localizer' in nodes) == saved
        assert ('local_ekf' in nodes) == (mode == 'ekf')
        assert nodes['lio_tf_filter'].parameters[1]['mode'] == mode
        if mode == 'ekf':
            ekf = nodes['local_ekf']
            assert not ekf.parameters[1]['publish_tf'] and 'imu0' not in ekf.parameters[1]
            assert ('/tf', '/niihan/fusion/unused_tf') in ekf.remappings
            assert ekf.parameters[1]['world_frame'] == ekf.parameters[1]['odom_frame'] == 'odom'
            assert ekf.parameters[1]['base_link_frame'] == 'base_nav'
            assert all(('/tf', '/niihan/fusion/unused_tf') not in getattr(n, 'remappings', [])
                       for name, n in nodes.items() if name != 'local_ekf')
            assert ('/niihan/fusion/glim', '/driver/fusion_glim') in ekf.remappings
            assert ('/odometry/filtered', '/driver/filtered') in ekf.remappings
        for name in ('health_supervisor', 'motion_gateway', 'lio_tf_filter', 'niihan_dashboard_node'):
            assert ('/niihan/wheel/odom', '/driver/wheel_odom') in nodes[name].remappings
        assert ('/niihan/drive/healthy', '/driver/drive_healthy') in nodes['health_supervisor'].remappings
        gateway = nodes['motion_gateway']
        assert not gateway.parameters[1]['drive_enabled']
        assert gateway.parameters[1]['max_linear_speed'] == .05
        assert ('/niihan/drive/cmd_vel', '/niihan/preview/drive/cmd_vel') in gateway.remappings
        assert nodes['health_supervisor'].parameters[1]['require_safety_input']
        assert nodes['health_supervisor'].parameters[1]['require_cliff']
        assert nodes['niihan_dashboard_node'].parameters[1]['timing_diagnostics']
        cfg = Path(nodes['glim_ros'].parameters[1]['config_path'])
        ros = json.loads((cfg/'config_ros.json').read_text())['glim_ros']
        assert ros['imu_topic'] == '/driver/imu' and ros['points_topic'] == '/driver/lidar_points'
        nav = yaml.safe_load((cfg.parent/'nav2.yaml').read_text())
        assert nav['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'] == speed
        assert nav['collision_monitor']['ros__parameters']['scan']['topic'] == '/driver/scan'
        assert '/driver/cliff_scan' in str(nav)
        assert nav['bt_navigator']['ros__parameters']['odom_topic'] == '/odom'
        shutil.rmtree(cfg.parent)


def test_pi_conflicting_inputs(site, monkeypatch):
    api, args = launch_args(monkeypatch, site)
    for name, value in [('use_sim_time', 'true'), ('timing_config_dir', '/other'),
                        ('cloud_topic', '/other'), ('nav2_config', '/other'), ('robot_model_urdf', '/bad')]:
        with pytest.raises(ValueError):
            api['stack'](dict(args, **{name: value}))
    edit(site/'bringup/hardware_pi5.yaml', ['drive_enabled'], True)
    with pytest.raises(ValueError, match='observer-only'):
        api['stack'](args)


def test_entrypoint_argument_handling(site, tmp_path):
    # Substitute empty setup files and a recorder for the unavailable ROS CLI.
    (tmp_path/'scripts').mkdir()
    (tmp_path/'install').mkdir()
    for name in ('setup.bash', 'scripts/environment.sh', 'install/local_setup.bash'):
        (tmp_path/name).write_text('# offline test\n')
    script = tmp_path/'scripts/preview.sh'
    script.write_text((ROOT/'scripts/run_industrial_preview.sh').read_text().replace(
        '/opt/ros/jazzy/setup.bash', str(tmp_path/'setup.bash')))
    binary = tmp_path/'ros2'
    binary.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    binary.chmod(0o755)
    env = dict(os.environ, PATH=str(tmp_path)+':'+os.environ['PATH'],
               NIIHAN_API_SECURITY_CONFIG=str(site/'topics.yaml'), NIIHAN_API_STATE_DIR=str(tmp_path/'state'))
    def run(*args):
        return subprocess.run(['bash', str(script), 'pi_config_dir:='+str(site), *args],
                              capture_output=True, env=env, text=True)
    result = run('mode:=auto', 'mode:=auto')
    assert result.returncode == 0 and result.stdout.count('mode:=auto') == 1
    same = run('topics_file:='+str(site/'topics.yaml'), 'nav2_config:='+str(site/'nav2/nav2.yaml'))
    assert same.returncode == 0 and 'topics_file:=' not in same.stdout
    assert run('node_params_file:=/other').returncode != 0
    for args in (['mode:=auto', 'mode:=mapping'], ['drive_enabled:=true'],
                 ['dashboard:=false'], ['use_sim_time:='], ['--ros-args']):
        assert run(*args).returncode != 0
    (site/'nav2/nav2.yaml').unlink()
    assert 'nav2/nav2.yaml' in run().stderr


def test_validated_full_profile(site):
    factory = SLAM/'config/nav2_dynamic_avoidance_jazzy.yaml'
    nav = site/'nav2/nav2.yaml'
    shutil.copyfile(factory, nav)
    edit(nav, ['controller_server', 'ros__parameters', 'FollowPath', 'desired_linear_vel'], .14)
    _, _, tuning = load_pi(site, factory)
    assert tuning['nav2_params']['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'] == .14
    edit(nav, ['collision_monitor', 'ros__parameters', 'cmd_vel_out_topic'], '/niihan/drive/cmd_vel')
    with pytest.raises(ValueError, match='protected field'):
        load_pi(site, factory)


def test_launch_cleanup_is_deferred(site, monkeypatch):
    api, args = launch_args(monkeypatch, site)
    cleanups = []
    monkeypatch.setitem(api['stack'].__globals__, 'atexit', SimpleNamespace(
        register=lambda callback, path, **kw: cleanups.append(lambda: callback(path, **kw))))
    nodes = api['stack'](args)
    cfg = Path(next(n for n in nodes if getattr(n, 'name', '') == 'glim_ros').parameters[1]['config_path'])
    assert (cfg/'config_ros.json').is_file()
    assert len(cleanups) == 1
    cleanups[0]()
    assert not cfg.parent.exists()
    assert (site/'glim/config_ros.json').is_file()


def test_bad_model_does_not_reserve_map(site, monkeypatch):
    api, args = launch_args(monkeypatch, site)
    Path(args['robot_model_urdf']).write_text('<robot name="incomplete"/>')
    with pytest.raises(ValueError, match='robot_model_urdf'):
        api['stack'](args)
    assert not Path(args['map_directory']).exists()


def test_pi_wrapper_does_not_block_simulation(tmp_path):
    for name in ('glim/config.json', 'site_identity.txt', 'scripts/environment.sh',
                 'install/local_setup.bash', 'setup.bash'):
        file = tmp_path/name
        file.parent.mkdir(exist_ok=True)
        file.write_text('# test\n')
    script = tmp_path/'scripts/entry.sh'
    script.write_text((ROOT/'scripts/run_industrial_preview.sh').read_text().replace(
        '/opt/ros/jazzy/setup.bash', str(tmp_path/'setup.bash')))
    ros = tmp_path/'ros2'
    ros.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    ros.chmod(0o755)
    arguments = ['use_sim_time:=true', 'mode:=mapping', 'environment_id:=testyard',
                 'cloud_topic:=/niihan/raw/lidar/points', 'navigation_scan_topic:=/niihan/navigation/scan',
                 'glim_config_dir:='+str(tmp_path/'glim'), 'site_identity_file:='+str(tmp_path/'site_identity.txt'),
                 'guard_status_topic:=/simulation_motion_gateway/guard_status',
                 'timing_diagnostics:=false', 'timing_config_dir:=/sim', 'map_directory:=/data/maps']
    env = dict(os.environ, PATH=str(tmp_path)+':'+os.environ['PATH'],
               NIIHAN_API_SECURITY_CONFIG=str(tmp_path/'site_identity.txt'), NIIHAN_API_STATE_DIR=str(tmp_path/'state'))
    result = subprocess.run(['bash', str(script), *arguments], env=env, capture_output=True, text=True, check=True)
    assert set(arguments) <= set(result.stdout.splitlines())
    assert 'nav2_autostart:=false' in result.stdout
