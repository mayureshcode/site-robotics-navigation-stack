"""Pi commissioning protocol. Physical drive safety remains independent of ROS."""
import hashlib
import hmac
import json
import os
import secrets

from .deployment_guard import fresh

CHANNEL = '/niihan/api/commissioning'
SOURCE = '/niihan/api/drive_source'
PHYSICAL = 'hardware_commissioning'
PREVIEW = 'hardware_preview'
ACTIONS = ('reset_hardware_guard', 'arm_hardware', 'disarm_hardware')


def launch_key():
    value = bytes.fromhex(os.environ.pop('NIIHAN_COMMISSION_SESSION', ''))
    if len(value) != 32:
        raise ValueError('Commissioning requires a private session from secured Pi launch')
    return value


def packet(key, action, challenge, map_id, now):
    """Both nodes run on the same Linux host, sharing CLOCK_MONOTONIC."""
    body = json.dumps([action, challenge, map_id, now], allow_nan=False)
    return hmac.new(key, body.encode(), hashlib.sha256).hexdigest() + ':' + body


class Authorization:
    """Consume authenticated single-use requests, never a persisted enable bit."""

    def __init__(self, key):
        self.key = key
        self.challenge = secrets.token_hex(16)
        self.last = None
        self.bound_map = None

    def invalidate(self):
        self.bound_map = None
        self.challenge = secrets.token_hex(16)

    def verify(self, raw, now, current_map):
        if not isinstance(raw, str) or len(raw) > 1024:
            return None
        mac, _, body = raw.partition(':')
        expected = hmac.new(self.key, body.encode(), hashlib.sha256).hexdigest()
        if not hmac.compare_digest(mac.encode(), expected.encode()):
            return None
        try:
            action, challenge, identity, sent = json.loads(body)
            if (action not in ('arm_hardware', 'reset_hardware_guard') or challenge != self.challenge
                    or not fresh(now, sent, .5) or not current_map or identity != current_map):
                return None
        except (ValueError, TypeError, OverflowError):
            return None
        self.challenge = secrets.token_hex(16)
        return action, challenge


def frame_ok(topic, msg):
    frame = msg.header.frame_id
    if topic == '/niihan/wheel/odom':
        return frame == 'odom' and msg.child_frame_id in ('base_nav', 'base_footprint')
    if topic == '/odom':
        return frame == 'odom' and msg.child_frame_id == 'base_nav'
    return frame == {'/scan': 'base_nav', '/niihan/imu/data': 'imu_link',
                     '/niihan/sensors/lidar/points': 'unitree_l2_link'}.get(topic, frame)


# One publisher on each required protected edge. External process names are free.
OWNERS = {
    '/niihan/drive/cmd_vel': 'motion_gateway',
    '/niihan/cmd_vel/safe': 'collision_monitor',
    '/niihan/cmd_vel/selected': 'command_arbiter',
    '/cmd_vel_smoothed': 'velocity_smoother',
    '/niihan/cmd_vel/manual': 'niihan_dashboard_node',
    '/niihan/motion_permitted': 'health_supervisor',
    '/niihan/e_stop': 'niihan_dashboard_node',
    '/niihan/api/control_permitted': 'niihan_dashboard_node',
    '/niihan/api/speed_policy': 'niihan_dashboard_node',
    '/niihan/api/motion_intent': 'niihan_dashboard_node',
    CHANNEL: 'niihan_dashboard_node',
    SOURCE: 'niihan_dashboard_node',
    '/motion_gateway/guard_status': 'motion_gateway',
    '/niihan/wheel/odom': None,
    '/niihan/drive/healthy': None,
    '/niihan/safety/drive_permitted': None,
    '/cliff/status': None,
    '/scan': 'sensor_adapter',
    '/niihan/imu/data': None,
    '/niihan/sensors/lidar/points': 'sensor_adapter',
    '/odom': 'lio_tf_filter',
}


def graph_errors(node):
    errors = []
    for source, owner in OWNERS.items():
        topic = node.resolve_topic_name(source)
        pubs = node.get_publishers_info_by_topic(topic)
        if len(pubs) != 1:
            errors.append(f'{topic} has {len(pubs)} publishers, expected one')
        elif owner and (pubs[0].node_name != owner or pubs[0].node_namespace != '/'):
            errors.append(f'{topic} expected /{owner}')
    if node.count_publishers('/niihan/cmd_vel/recovery'):
        errors.append('Unexpected recovery command publisher')
    consumers = node.get_subscriptions_info_by_topic('/niihan/drive/cmd_vel')
    if not any(item.topic_type == 'geometry_msgs/msg/Twist' for item in consumers):
        errors.append('No external drive subscriber')
    return errors


def operating_state(enabled, estop, latched, reason, ready, stationary, idle):
    if estop:
        return 'emergency_stopped'
    if latched and reason != 'startup':
        return 'fault_latched'
    if not ready:
        return 'waiting_for_prerequisites'
    if enabled and not latched:
        return 'armed'
    if stationary and idle and not latched:
        return 'ready_for_commissioning'
    return 'disarmed'
