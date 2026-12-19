"""Run production callbacks on deterministic clocks, with no ROS graph or motion."""
import ast
import json
import math
from pathlib import Path
import shutil
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import yaml

from niihan_bringup import deployment_guard, spatial_policy, timing
from niihan_bringup.contracts import DriveState
from niihan_bringup.timing_config import BOUNDS, load_profile, simulation_overlay

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "src/niihan_bringup/config"
SLAM = ROOT / "src/niihan_slam/config"
BRIDGE = ROOT / "src/niihan_dashboard/niihan_dashboard/ros_bridge.py"
COMMON = ROOT / "src/niihan_bringup/niihan_bringup/common_nodes.py"


def callbacks(path, cls, methods=None):
    # Same injection boundary as docker/simulation/test_sim_transitions.py.
    tree = ast.parse(path.read_text())
    node = next(n for n in tree.body if getattr(n, "name", "") == cls)
    node.bases = []
    node.body = [fn for fn in node.body if isinstance(fn, ast.FunctionDef)
                 and fn.name != "__init__" and (methods is None or fn.name in methods)]
    env = dict(vars(deployment_guard), **vars(spatial_policy))
    env.update(Node=object, math=math, json=json, timed=timing.timed, fault=timing.fault,
               time=NS(monotonic=lambda: 10., time_ns=lambda: 1234),
               Twist=lambda: NS(linear=NS(), angular=NS()), String=NS,
               TransformException=LookupError, synchronized=lambda fn:fn,
               rclpy=NS(time=NS(Time=lambda: 0)))
    exec(compile(ast.Module([node], []), str(path), "exec"), env)
    return env[cls]()


def transform(ns=10_000_000_000):
    sec, nano = divmod(ns, 10**9)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=nano)),
              transform=NS(translation=NS(x=0., y=0., z=0.), rotation=NS(x=0., y=0., z=0., w=1.)))


def gateway(diagnostics=True):
    g = callbacks(COMMON, "MotionGateway")
    g.__dict__.update(hardened=True, require_lease=True, require_spatial=True, estop_seen=True,
                      state=DriveState(enabled=True, permitted=True), guard=deployment_guard.FaultLatch(),
                      limits=load_profile(CONFIG, True)["limits"], timing_diagnostics=diagnostics,
                      lease_ok=True, intent=True, intent_since=9., last_guard_report=0.,
                      last_output=(.1, 0.), last_tick=9.98, policy=("site", []), map_id="site",
                      max_linear=.3, max_angular=.6, linear_accel=.3, angular_accel=.6,
                      blocker=None, pending_fault=None, wheel_stationary=True, zone_margin=.7,
                      get_logger=Mock(), pub=Mock(), guard_pub=Mock(), policy_tf=Mock())
    g.get_clock = lambda: NS(now=lambda:NS(nanoseconds=10**10))
    g.policy_tf.lookup_transform.return_value = transform()
    g.area = ([dict(x=x, y=y) for x,y in [(-5,-5),(5,-5),(5,5),(-5,5)]], [])
    for key in ("wheel", "permission", "lease", "intent", "map", "policy"):
        setattr(g, key+"_time", 10.)
    assert g.guard.reset(8., True, True, True)
    g.state.receive(.1, 0., 9.99)
    return g


@pytest.mark.parametrize("field,key,name", [
    ("permission_time", "health", "health"), ("lease_time", "lease", "control_lease"),
    ("intent_time", "intent", "intent_heartbeat"), ("wheel_time", "wheel", "wheel_odom"),
    ("policy_time", "policy", "spatial_policy"), ("map_time", "map", "map_identity"),
    ("command", "command", "protected_command"), ("tf", "tf", "tf_invalid")])
def test_independent_loss(field, key, name):
    g = gateway()
    g.tick()
    assert g.last_output[0] > 0
    age = g.limits[key]+.001
    if field == "command":
        g.state.received = 10.-age
    elif field == "tf":
        g.policy_tf.lookup_transform.return_value = transform(round((10.-age)*1e9))
    else:
        setattr(g, field, 10.-age)
    g.tick()
    assert g.guard.latched and g.last_output == (0., 0.)
    assert g.pub.publish.call_args.args[0].linear.x == 0.
    detail = dict(g.guard.first_fault)
    assert detail["prerequisite"] == name and detail["unix_ns"] == 1234
    assert detail["age_s"] == pytest.approx(age) and detail["limit_s"] == g.limits[key]
    g.estop(NS(data=True))
    g.lease(NS(data=False))
    assert g.guard.first_fault == detail


@pytest.mark.parametrize("diagnostics", [True, False])
def test_tf_loss_and_deliberate_recovery(diagnostics):
    g = gateway(diagnostics)
    g.policy_tf.lookup_transform.side_effect = LookupError
    g.tick()
    assert g.last_output == (0., 0.) and g.guard.latched
    if diagnostics:
        assert g.guard.first_fault["prerequisite"] == "tf_missing"
    else:
        assert g.guard.first_fault is None
    g.policy_tf.lookup_transform.side_effect = None
    g.state.receive(.1, 0., 10.)
    g.tick()
    assert g.last_output == (0., 0.) and g.guard.latched
    assert not g.reset_fault(None, NS()).success
    g.intent = False
    g.wheel_stationary = False
    assert not g.reset_fault(None, NS()).success
    g.wheel_stationary = True
    assert g.reset_fault(None, NS()).success and g.guard.first_fault is None
    assert not g.guard.permits(10., 10., True, True)


def test_new_heartbeat_does_not_extend_command_deadline():
    g = gateway()
    g.intent_since = 5.474
    g.motion_intent(NS(data=True))
    assert g.intent_since == 5.474 and g.intent_time == 10.
    g.state.received = 9.75
    g.tick()
    assert not g.guard.latched
    g.state.received = 9.749
    g.tick()
    assert g.guard.reason == "protected_command_timeout"
    assert g.last_output == (0., 0.)


@pytest.mark.parametrize("name", ["health_denied", "control_denied", "e_stop"])
def test_immediate_negative_signal(name):
    g = gateway()
    dict(health_denied=g.permission, control_denied=g.lease, e_stop=g.estop)[name](NS(data=name=="e_stop"))
    g.tick()
    assert g.guard.first_fault["prerequisite"] == name and g.last_output == (0., 0.)


@pytest.mark.parametrize("key", list(BOUNDS))
def test_cannot_relax_or_redefine_bounds(tmp_path, key):
    shutil.copytree(CONFIG, tmp_path, dirs_exist_ok=True)
    path = tmp_path/"safety_limits.yaml"
    config = yaml.safe_load(path.read_text())
    for bad in [True, float("nan"), float("inf"), 0., BOUNDS[key][1]+.001]:
        config[key][1] = bad
        path.write_text(yaml.safe_dump(config))
        with pytest.raises(ValueError):
            load_profile(tmp_path, True)
    config[key][2] = config[key][1]
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError):
        load_profile(tmp_path, True)
    assert load_profile(tmp_path, False)["limits"][key] == BOUNDS[key][1]


def test_pi_locked_and_sim_overlay(tmp_path):
    shutil.copytree(CONFIG, tmp_path, dirs_exist_ok=True)
    hw = load_profile(tmp_path, False)
    assert not hw["drive_enabled"] and not hw["use_sim_time"]
    hw["limits"]["command"] = .251
    (tmp_path/"hardware_pi5.yaml").write_text(yaml.safe_dump(hw))
    with pytest.raises(ValueError):
        load_profile(tmp_path, False)
    shutil.copytree(SLAM, tmp_path/"glim")
    profile = load_profile(tmp_path, True)
    params = yaml.safe_load((SLAM/"nav2_dynamic_avoidance_jazzy.yaml").read_text())
    old = json.dumps(params)
    simulation_overlay(profile, params, tmp_path/"glim")
    assert old == json.dumps(params)
    profile["localization"].update(override_glim=True, preprocess_threads=1)
    simulation_overlay(profile, params, tmp_path/"glim")
    assert json.loads((tmp_path/"glim/config_preprocess.json").read_text())["preprocess"]["num_threads"] == 1
    with (tmp_path/"navigation.yaml").open("a") as f:
        f.write("controller_hz: 20\n")
    with pytest.raises(ValueError):
        load_profile(tmp_path, True)


def test_measurement_tf_wait_drop_and_recovery():
    from collections import deque
    n = callbacks(COMMON, "SensorAdapter", ["retry_cloud"])
    n.tf, n.project_cloud, n.get_logger = Mock(), Mock(), Mock()
    n.last_scan_ns = 0
    stamp = NS(nanoseconds=33)
    n.pending = deque([(9.75, stamp, "expired"), (9.98, stamp, "current")])
    n.tf.can_transform.return_value = False
    n.retry_cloud()
    assert len(n.pending) == 1 and not n.project_cloud.called
    n.tf.can_transform.return_value = True
    n.retry_cloud()
    n.project_cloud.assert_called_once_with("current", stamp)


def test_stalled_localization_triggers_dashboard_stop():
    n = callbacks(BRIDGE, "ROSBridgeNode", ["_update_pose_from_tf", "safety_loop", "_trigger_estop"])
    n.__dict__.update(timing_diagnostics=True, telemetry=dict(gnss={}, pose={}, localization={}, slam={}),
        _last_ros_time=10., _last_tf_stamp=10., _last_tf_advance=6., tf_buffer=Mock(),
        global_frame="map", base_frame="base_footprint", pose_future_tolerance=.1,
        pose_max_age=1., pose_freeze_timeout=3., gnss_fix_received=0., gnss_metrics_received=0.,
        hardened=False, _active_navigation={"handle":True}, safety_manager=NS(estop_active=False),
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=10**10)), get_logger=Mock(),
        _requires_map_policy=lambda:False, get_parameter=lambda k:NS(value=False),
        _publish_estop=Mock(), _stop_navigation=Mock(), cmd_vel_pub=Mock(),
        _check_arrival=Mock(), _check_capture=Mock(), _check_obstacle_hold=Mock())
    n.safety_manager.trigger_estop = lambda:setattr(n.safety_manager, "estop_active", True)
    n.tf_buffer.lookup_transform.return_value = transform()
    n.safety_loop()
    assert n.safety_manager.estop_active and not n.pose_valid and n.cmd_vel_pub.publish.called
    assert n.telemetry["localization"]["timing"] == "INVALID"
    n._stop_navigation.assert_called_once()
    n.tf_buffer.lookup_transform.side_effect = LookupError
    assert not n._update_pose_from_tf() and n.telemetry["localization"]["timing"] == "UNAVAILABLE"


def test_delayed_warning_does_not_override_pose_validity():
    n = callbacks(BRIDGE, "ROSBridgeNode", ["_update_pose_from_tf"])
    n.__dict__.update(timing_diagnostics=True, telemetry=dict(pose={}, localization={}),
        _last_ros_time=10., _last_tf_stamp=None, _last_tf_advance=None, tf_buffer=Mock(),
        global_frame="map", base_frame="base_footprint", pose_future_tolerance=.1,
        pose_max_age=1., pose_freeze_timeout=3., hardened=True, _last_checked_stamp=None,
        _pose_discontinuity=False, get_clock=lambda:NS(now=lambda:NS(nanoseconds=10**10)))
    n._update_pose_from_tf.__globals__["euler_from_quaternion"] = lambda *args:(0.,0.,0.)
    n.tf_buffer.lookup_transform.return_value = transform(9_400_000_000)
    assert n._update_pose_from_tf() and n.pose_valid
    assert n.telemetry["localization"]["timing"] == "DELAYED"
    n.tf_buffer.lookup_transform.return_value = transform(8_900_000_000)
    assert not n._update_pose_from_tf() and not n.pose_valid
    assert n.telemetry["localization"]["timing"] == "INVALID"


def test_map_and_boundary_diagnostics():
    g = gateway()
    g.map_id = "other"
    g.tick()
    assert g.guard.first_fault["prerequisite"] == "map_mismatch" and g.last_output == (0., 0.)
    g = gateway()
    g.policy_tf.lookup_transform.return_value.transform.translation.x = 6.
    g.tick()
    assert g.guard.first_fault["prerequisite"] == "operating_area" and g.last_output == (0., 0.)
