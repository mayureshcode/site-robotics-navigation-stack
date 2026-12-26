"""Commissioning tests with real callbacks and isolated, in-process ROS stand-ins."""
import ast
import asyncio
import hashlib
import json
import math
import secrets
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import yaml

from niihan_bringup import commissioning as pi
from niihan_bringup.deployment_guard import FaultLatch
from niihan_bringup.timing_config import load_profile
from niihan_dashboard.industrial_api import ControlSession
from niihan_dashboard.mission_manager import MissionManager
from test_pi_config import reference, site, launch_args  # noqa: F401 (fixtures)
from test_tuning import ROOT

sys.path.insert(0, str(ROOT/'tests'))
from test_navigation_timing import BRIDGE, COMMON, callbacks, gateway
sys.path.pop(0)


def profile(site, mode=pi.PHYSICAL, **overrides):
    path = site/'bringup/hardware_pi5.yaml'
    data = yaml.safe_load(path.read_text())
    data.update(operating_mode=mode, **overrides)
    path.write_text(yaml.safe_dump(data))
    return path


def test_legacy_defaults(site):
    path = profile(site)
    data = yaml.safe_load(path.read_text())
    del data['operating_mode'], data['autonomy_validated']
    path.write_text(yaml.safe_dump(data))
    assert load_profile(path.parent, False)['operating_mode'] == pi.PREVIEW


@pytest.mark.parametrize('mode,changes', [
    ('simulation', {}), ('invalid', {}), (pi.PREVIEW, {'autonomy_validated': True}),
    (pi.PHYSICAL, {'autonomy_validated': 'true'}), (pi.PHYSICAL, {'drive_enabled': True}),
    (pi.PHYSICAL, {'use_sim_time': True}), (pi.PHYSICAL, {'sync_scan_tf': True}),
])
def test_invalid_profile(site, mode, changes):
    path = profile(site, mode, **changes)
    with pytest.raises(ValueError):
        load_profile(path.parent, False)


@pytest.mark.parametrize('mode,auto', [(pi.PREVIEW, False), (pi.PHYSICAL, False), (pi.PHYSICAL, True)])
def test_sensorless_launch_and_restart(site, monkeypatch, mode, auto):
    profile(site, mode, autonomy_validated=auto)
    builder, args = launch_args(monkeypatch, site)
    sessions = []
    for _ in range(2):
        nodes = {n.name: n for n in builder['stack'](args) if hasattr(n, 'name')}
        drive = nodes['motion_gateway']
        ui = nodes['niihan_dashboard_node']
        assert ui.parameters[1]['operating_mode'] == mode
        assert ui.parameters[1]['autonomy_validated'] is auto
        assert nodes['command_arbiter'].parameters[1]['allow_auto'] is auto
        assert ui.parameters[1]['odometry_mode'] == 'ekf'
        assert not drive.parameters[1]['drive_enabled']
        assert nodes['health_supervisor'].parameters[1]['require_safety_input']
        assert ('/niihan/cmd_vel', '/niihan/cmd_vel/safe') in drive.remappings
        routes = dict(drive.remappings)
        if mode == pi.PHYSICAL:
            assert '/niihan/drive/cmd_vel' not in routes
            assert drive.parameters[1]['commissioning']
            assert drive.additional_env == ui.additional_env
            assert {n for n in nodes if hasattr(nodes[n], 'additional_env')} == {
                'motion_gateway', 'niihan_dashboard_node'}
            sessions.append(drive.additional_env)
        else:
            assert routes['/niihan/drive/cmd_vel'] == '/niihan/preview/drive/cmd_vel'
            assert not hasattr(drive, 'additional_env')
    if sessions:
        assert sessions[0] != sessions[1]


def rig():
    g = gateway()
    g.authorize.__globals__['pi'] = pi
    g.physical = True
    g.state.enabled = g.intent = False
    g.intervals = None
    g.guard = FaultLatch()
    g.safety_at = 10.
    g.safety_ok = True
    g.graph_at = -math.inf
    g.authorization = pi.Authorization(secrets.token_bytes(32))
    g.resolve_topic_name = lambda name: name
    g.get_publishers_info_by_topic = lambda t: [NS(node_name=pi.OWNERS[t], node_namespace='/')]
    g.count_publishers = lambda _: 0
    g.get_subscriptions_info_by_topic = lambda _: [NS(topic_type='geometry_msgs/msg/Twist')]
    return g


def request(g, action, when=10.):
    raw = pi.packet(g.authorization.key, action, g.authorization.challenge, 'site', when)
    g.authorize(NS(data=raw))
    return raw


def armed():
    g = rig()
    request(g, 'reset_hardware_guard')
    assert not g.guard.latched and not g.state.enabled
    request(g, 'arm_hardware')
    assert g.state.enabled and not math.isfinite(g.state.received)
    return g


def test_separate_reset_arm_stop_and_restart():
    g = rig()
    g.tick()
    assert not g.state.enabled and g.last_output == (0, 0)
    request(g, 'arm_hardware')
    assert g.guard.latched and not g.state.enabled
    request(g, 'reset_hardware_guard')
    old = request(g, 'arm_hardware')
    assert g.state.enabled and g.last_output == (0, 0)
    g.estop(NS(data=True))
    assert not g.state.enabled and g.guard.latched and g.last_output == (0, 0)
    g.estop(NS(data=False))
    request(g, 'reset_hardware_guard')
    g.authorize(NS(data=old))
    assert not g.state.enabled
    h = rig()
    h.authorize(NS(data=old))
    assert h.guard.latched and not h.state.enabled


def test_signed_request_bound_to_session_map_and_time():
    g = rig()
    auth = g.authorization
    for key, stamp, site_id in [(b'bad', 10., 'site'), (auth.key, 9., 'site'),
                                (auth.key, 11., 'site'), (auth.key, 10., 'other')]:
        g.authorize(NS(data=pi.packet(key, 'reset_hardware_guard', auth.challenge, site_id, stamp)))
    for bogus in [None, 'not-a-packet', 'invalid:body', '𝘟:message']:
        g.authorize(NS(data=bogus))
    assert g.guard.latched and not g.state.enabled


@pytest.mark.parametrize('name,value', [
    ('safety_ok', False), ('safety_at', 9.), ('wheel_time', 9.),
    ('lease_ok', False), ('map_id', 'other'), ('intent_time', 9.),
    ('permission_time', 9.), ('policy_time', 9.), ('estop_seen', False),
])
def test_loss_revokes_arm(name, value):
    g = armed()
    old = getattr(g, name)
    setattr(g, name, value)
    g.tick()
    setattr(g, name, old)
    g.tick()
    assert g.guard.latched and not g.state.enabled and g.last_output == (0, 0)


def test_missing_drive_health_or_wheel_motion_blocks_reset():
    g = rig()
    g.permission(NS(data=False))
    request(g, 'reset_hardware_guard')
    assert g.guard.latched
    g.permission(NS(data=True))
    g.wheel_stationary = False
    request(g, 'reset_hardware_guard')
    assert g.guard.latched
    g.wheel_stationary = True
    g.intent = True
    request(g, 'reset_hardware_guard')
    assert g.guard.latched


def test_independent_negative_input_and_command_watchdog():
    g = armed()
    g.safety_input(NS(data=False))
    assert g.guard.latched and not g.state.enabled
    g = armed()
    g.intent = True
    g.intent_since = 9.7
    g.state.receive(.1, 0., 9.7)
    g.tick()
    assert g.guard.reason == 'protected_command_timeout' and g.last_output == (0, 0)


def test_post_arm_new_command_required_and_capped():
    g = armed()
    clock = g.authorize.__globals__['time']
    clock.monotonic = lambda: 10.02
    g.motion_intent(NS(data=True))
    g.tick()
    assert g.last_output == (0, 0)
    clock.monotonic = lambda: 10.04
    g.command(NS(linear=NS(x=2.), angular=NS(z=-4.)))
    g.tick()
    assert 0 < g.last_output[0] <= .3 and -.6 <= g.last_output[1] < 0
    g.permission(NS(data=False))
    g.tick()
    assert g.guard.latched and g.last_output == (0, 0)


@pytest.mark.parametrize('bad_topic', ['/niihan/drive/cmd_vel', '/niihan/wheel/odom',
                                       '/niihan/cmd_vel/safe', '/niihan/safety/drive_permitted'])
def test_duplicate_authority(bad_topic):
    g = armed()
    original = g.get_publishers_info_by_topic
    g.get_publishers_info_by_topic = lambda t: original(t) * (2 if t == bad_topic else 1)
    g.graph_at = -math.inf
    g.tick()
    assert g.guard.latched and not g.state.enabled and bad_topic in g.graph_faults[0]


def test_wrong_monitor_and_missing_consumer():
    g = rig()
    original = g.get_publishers_info_by_topic
    g.get_publishers_info_by_topic = lambda t: (
        [NS(node_name='other', node_namespace='/')] if t.endswith('/safe') else original(t))
    g.get_subscriptions_info_by_topic = lambda _: [NS(topic_type='geometry_msgs/msg/TwistStamped')]
    request(g, 'reset_hardware_guard')
    assert len(g.graph_faults) == 2 and g.guard.latched


def test_wheel_frames_and_stamps():
    g = armed()
    sample = NS(header=NS(frame_id='odom', stamp=NS(sec=10, nanosec=0)),
                child_frame_id='base_nav', twist=NS(twist=NS(linear=NS(x=0., y=0.), angular=NS(z=0.))))
    g.wheel_stamp = -math.inf
    g.wheel(sample)
    assert g.wheel_stationary and g.wheel_time == 10.
    g.wheel_time = 9.
    for sec in [9, 10, 12]:
        sample.header.stamp.sec = sec
        g.wheel(sample)
        assert g.wheel_time == 9.
    sample.child_frame_id = 'imu_link'
    g.wheel(sample)
    g.tick()
    assert g.guard.latched and not g.state.enabled


def test_supervisor_reports_missing_inputs():
    h = callbacks(COMMON, 'HealthSupervisor', {'check'})
    h.check.__globals__['Bool'] = NS
    h.last, h.timeout, h.require_wheel = {}, 1., True
    h.quality, h.cliff = 'unknown', 'UNKNOWN'
    h.require_safety_input = h.require_cliff = True
    h.drive_ok = h.safety_ok = h.require_gnss = False
    h.allowed, h.status = Mock(), Mock()
    h.check()
    state = json.loads(h.status.publish.call_args.args[0].data)
    assert not state['ready']
    assert not any(state['checks'].values())
    assert 'drive_fault' in state['faults'] and 'independent_safety_input_unavailable' in state['faults']


def server(tmp_path):
    # Execute the production WebSocket authorization handlers without starting ROS or a socket.
    tree = ast.parse(BRIDGE.with_name('dashboard_node.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'DashboardServer')
    ns = dict(asyncio=asyncio, pi=pi)
    exec(compile(ast.Module([cls], []), 'DashboardServer', 'exec'), ns)
    srv = ns['DashboardServer']()
    token = secrets.token_hex(32)
    principals = {name: dict(role=role, token_sha256=hashlib.sha256(secret.encode()).hexdigest())
                  for name, role, secret in [('operator', 'operator', token),
                                             ('observer', 'viewer', secrets.token_hex(32))]}
    srv.security = ControlSession({'principals': principals}, tmp_path/'audit.sqlite')
    assert srv.security.authenticate('operator', token) == 'operator'
    assert srv.security.authenticate('operator', token[::-1]) is None
    srv.ros_node = Mock(operating_mode=pi.PHYSICAL, hardened=True)
    srv.ros_node.get_parameter.return_value.value = False
    return srv


def send(srv, action, role='operator', conn='a', request_id=None):
    cmd = dict(action=action, request_id=request_id or secrets.token_hex(12), map_id='site')
    return asyncio.run(srv.secured_command(cmd, role, role, conn))['success']


def test_api_owner_preview_and_audit(tmp_path):
    srv = server(tmp_path)
    assert not send(srv, 'acquire_control', 'viewer')
    assert not send(srv, 'arm_hardware')
    assert send(srv, 'acquire_control')
    assert not send(srv, 'arm_hardware', conn='other')
    assert not send(srv, 'reset_simulation_guard')
    srv.ros_node.request_hardware.assert_not_called()
    srv.ros_node.request_hardware.return_value = ('challenge', '')
    srv.ros_node._guard_status = dict(enabled=True, latched=False, state='armed',
                                      result=dict(ticket='challenge', ok=True))
    assert send(srv, 'arm_hardware', request_id='once')
    assert not send(srv, 'arm_hardware', request_id='once')
    srv.ros_node.request_hardware.assert_called_once()
    assert send(srv, 'release_control')
    srv.ros_node.process_command.assert_called_with({'action': 'estop'})
    srv.ros_node.operating_mode = pi.PREVIEW
    assert not send(srv, 'acquire_control')
    assert not send(srv, 'joystick')
    srv.security.close()


def test_operator_disarm_asserts_stop(tmp_path):
    srv = server(tmp_path)
    assert send(srv, 'acquire_control')
    srv.ros_node._guard_received = 1.
    def stop(cmd):
        assert cmd == {'action': 'estop'}
        srv.ros_node._guard_received = 2.
        srv.ros_node._guard_status = dict(enabled=False, state='emergency_stopped')
    srv.ros_node.process_command.side_effect = stop
    assert send(srv, 'disarm_hardware')
    srv.security.close()


def test_gateway_and_operator_handshake():
    g = rig()
    bridge = callbacks(BRIDGE, 'ROSBridgeNode', {'request_hardware'})
    bridge.request_hardware.__globals__.update(pi=pi)
    bridge.commission_key = g.authorization.key
    bridge.commission_pub = NS(publish=g.authorize)
    bridge._active_map_id = lambda: 'site'
    bridge._policy_ready = bridge.check_nav2 = lambda: True
    bridge._api_lease_active = bridge.physical = bridge.pose_valid = True
    bridge._api_lease_time = bridge._health_received = bridge._guard_received = 10.
    bridge.safety_manager = NS(estop_active=False)
    bridge._motion_intent = False
    bridge._active_navigation = None
    bridge.telemetry = {'hardware_health': {'ready': True}}
    g.tick()
    for action in ['reset_hardware_guard', 'arm_hardware']:
        bridge._guard_status = json.loads(g.guard_pub.publish.call_args.args[0].data)
        assert not bridge.request_hardware(action, 'old-map')[0]
        ticket, _ = bridge.request_hardware(action, 'site')
        assert ticket and g.authorization.last == {'ticket': ticket, 'ok': True}
    assert g.state.enabled and g.last_output == (0, 0)


def test_arbiter_source_exclusion():
    path = ROOT/'src/niihan_description/niihan_description/command_arbiter.py'
    a = callbacks(path, 'CommandArbiter')
    a.estop_active = a.allow_auto = False
    a.commissioning = True
    a.source, a.source_time, a.source_timeout = None, 0., .25
    a.cmds, a.cmd_times = dict.fromkeys((1, 2, 3)), dict.fromkeys((1, 2, 3))
    a.cmd_pub, a._watchdog_clock = Mock(), Mock()
    a.evaluate_commands = Mock()
    cmd = NS(linear=NS(x=.1, y=0., z=0.), angular=NS(x=0., y=0., z=0.))
    a.select_source(NS(data='auto'))
    a.cmd_cb(cmd, 1)
    assert a.cmds[1] is None
    a.select_source(NS(data='manual'))
    a.cmd_cb(cmd, 1)
    a.cmd_cb(cmd, 3)
    assert a.cmds[1] is None and a.cmds[3] is cmd
    a.allow_auto = True
    a.select_source(NS(data='auto'))
    a.cmd_cb(cmd, 1)
    assert a.cmds[1] is cmd and a.cmds[3] is None
    a.select_source(NS(data='idle'))
    assert not any(a.cmds.values())


def patrol(repeat, count=2):
    b = callbacks(BRIDGE, 'ROSBridgeNode')
    m = b.mission_manager = MissionManager()
    for i in range(count):
        m.add_waypoint(i, 0.)
    assert m.write_mission()[0] and m.start_mission(repeat)
    b.navigation = {}
    b.get_logger = b.cmd_vel_pub = Mock()
    b._can_start_navigation = Mock(return_value=(True, 'ok'))
    b._dispatch_target = Mock(return_value=(True, 'ok'))
    b._active_navigation = dict(kind='mission', targets=list(m.waypoints),
                                index=0, cancelling=False, request_id=1)
    return b, b._active_navigation


@pytest.mark.parametrize('repeat', [0, -1, True, None, 1.2, '2', 10001])
def test_bad_patrol(repeat):
    with pytest.raises(ValueError):
        patrol(repeat)


@pytest.mark.parametrize('repeat', [1, 2, 4])
def test_finite_patrol(repeat):
    b, op = patrol(repeat)
    for index in range(2*repeat):
        assert op['index'] == index % 2
        b._complete_arrival(op)
    status = b.mission_manager.get_status()
    assert status['state'] == 'COMPLETED' and status['cycle'] == repeat
    assert b._active_navigation is None and b._dispatch_target.call_count == 2*repeat-1
    assert not MissionManager().start_mission()


def test_continuous_pause_resume_cancel_no_replay():
    b, op = patrol('continuous')
    for _ in range(5):
        b._complete_arrival(op)
    assert b.mission_manager.cycle == 3 and op['index'] == 1
    op['handle'] = Mock()
    assert b.pause_mission()[0]
    b._goal_result(Mock(), op, 1)
    assert b.mission_manager.state == 'PAUSED'
    b._complete_arrival(op)
    assert op['index'] == 1 and b.resume_mission()[0]
    b._stop_navigation('operator cancel')
    b._complete_arrival(op)
    assert b.mission_manager.state == 'CANCELLED' and b.mission_manager.cycle == 3


def test_patrol_stops_at_unsafe_return():
    b, op = patrol('continuous')
    b._complete_arrival(op)
    b._can_start_navigation.return_value = False, 'guard latched'
    b._trigger_estop = Mock()
    b._complete_arrival(op)
    b._trigger_estop.assert_called_once()
    assert b._active_navigation is None and b.mission_manager.state == 'FAILED'
    assert b._dispatch_target.call_count == 1


def test_manual_validation_required_before_auto():
    b = callbacks(BRIDGE, 'ROSBridgeNode')
    b.physical, b.autonomy_validated = True, False
    for action in ['set_mode', 'start_mission', 'resume_mission', 'nav_goal', 'return_to_dock']:
        assert not b._process_command(action, {'mode': 'AUTO'})['success']


def test_pi_image_contract():
    deploy = ROOT/'deploy/pi5'
    settings = yaml.safe_load((deploy/'compose.yaml').read_text())['services']['navigation-preview']
    assert settings['platform'] == 'linux/arm64'
    assert settings['cap_drop'] == ['ALL'] and './config:/config:ro' in settings['volumes']
    assert settings['restart'] == 'no'
    for script in [deploy/'manage.sh', ROOT/'scripts/package_pi5.sh']:
        assert settings['image'] in script.read_text()
    assert 'for operating in hardware_preview hardware_commissioning' in (
        ROOT/'scripts/package_pi5.sh').read_text()
