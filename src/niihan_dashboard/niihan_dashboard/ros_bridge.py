import base64
import copy
from functools import wraps
import json
import math
import os
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import JointState, Imu, Image, PointCloud2, NavSatFix, BatteryState
from std_msgs.msg import Bool, String
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo, CollisionMonitorState
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from cv_bridge import CvBridge

from niihan_dashboard.safety_manager import SafetyManager
from niihan_dashboard.mission_manager import MissionManager
from niihan_dashboard.geofence_manager import GeofenceManager
from niihan_dashboard.industrial_api import MissionStore, CaptureStore, battery_payload, capture_spec, hold_decision
from niihan_bringup.timing import timed
from niihan_bringup import commissioning as pi
from niihan_bringup.spatial_policy import validate_zones, validate_operating_area
from niihan_bringup.deployment_guard import pose_continuous, grid_fingerprint


def synchronized(method):
    """Websocket commands and ROS callbacks share mission/action state."""
    @wraps(method)
    def locked(self, *args, **kwargs):
        with self._state_lock:
            return method(self, *args, **kwargs)
    return timed(locked)


def euler_from_quaternion(x, y, z, w):
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


class ROSBridgeNode(Node):
    def __init__(self):
        super().__init__('dashboard_ros_bridge')
        self.timing_diagnostics = self.declare_parameter('timing_diagnostics', False).value
        self._state_lock = threading.RLock()
        for name, value in (('global_frame', 'map'), ('robot_base_frame', 'base_footprint'),
                            ('pose_max_age', 1.0), ('pose_future_tolerance', 0.1),
                            ('pose_freeze_timeout', 3.0), ('require_health', False), ('slam_cloud_topic', '/vortex/point_cloud_map'),
                            ('goal_verify_position_tolerance', 0.25),
                            ('arrival_dwell_seconds',1.0),('rtk_goal_verification',False),('rtk_goal_tolerance',0.10),
                            ('geofence_margin', 0.45)):
            self.declare_parameter(name, value)
        self.global_frame = self.get_parameter('global_frame').value
        self.base_frame = self.get_parameter('robot_base_frame').value
        self.pose_max_age = float(self.get_parameter('pose_max_age').value)
        # ROS age bounds pose accuracy; wall time separately detects a paused clock.
        self.pose_freeze_timeout = float(self.get_parameter('pose_freeze_timeout').value)
        self.pose_future_tolerance = float(self.get_parameter('pose_future_tolerance').value)
        self.goal_verify_position_tolerance = float(self.get_parameter('goal_verify_position_tolerance').value)
        self.arrival_dwell_seconds=float(self.get_parameter('arrival_dwell_seconds').value)
        self.rtk_goal_verification=bool(self.get_parameter('rtk_goal_verification').value)
        self.rtk_goal_tolerance=float(self.get_parameter('rtk_goal_tolerance').value)
        if not math.isfinite(self.arrival_dwell_seconds) or self.arrival_dwell_seconds<=0:raise ValueError('Arrival dwell must be positive')
        if self.rtk_goal_verification and (self.arrival_dwell_seconds<1. or not 0<self.rtk_goal_tolerance<=.10):raise ValueError('RTK verification requires at least 1 second and at most 0.10 m tolerance')
        self.rtk_pose=None;self.rtk_received=-math.inf
        self.rtk_wall_timeout=2.0 if self.get_parameter('use_sim_time').value else .5
        self.create_subscription(Odometry,'/niihan/gnss/map_pose',self.rtk_pose_callback,10)
        self.map_save=self.create_client(Trigger,'/niihan/slam/save_map')
        self.trial_status=self.create_publisher(String,'/niihan/trial/status',10)
        self.geofence_margin = float(self.get_parameter('geofence_margin').value)
        self.geofence_manager = GeofenceManager()
        self.safety_manager = SafetyManager(geofence_manager=self.geofence_manager)
        self.mission_manager = MissionManager(geofence_manager=self.geofence_manager)
        self.cv_bridge = CvBridge()
        self.telemetry = {
            'pose': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
            'velocity': {'linear_x': 0.0, 'linear_y': 0.0, 'angular_z': 0.0},
            'imu': {'ax': 0.0, 'ay': 0.0, 'az': 0.0, 'wx': 0.0, 'wy': 0.0, 'wz': 0.0},
            'localization': {'source': 'TF', 'health': 'UNAVAILABLE', 'confidence': None, 'age': None},
        }
        # Independent wheel feedback is used only to verify that motion stopped.
        # GLIM odometry /odom remains the position/localization input.
        self._wheel_motion = None
        self._wheel_received = -math.inf
        self._wheel_stamp = -math.inf
        self._wheel_max_age = 0.75

        self.pose_valid = False
        self._last_tf_stamp = None
        self._last_tf_advance = None
        self._last_ros_time = None
        self.map_data = None
        self.map_generation = 0
        self._map_info = None
        self._map_geometry = None
        self.robot_model_json = None
        self.robot_model_generation = 0
        self.joint_state_json = None
        self.joint_state_generation = 0
        self.latest_image = None
        self.camera_metadata = {}
        self._image_received = -math.inf
        self._battery = None
        self._battery_received = -math.inf
        self._slam_identity = None
        self._slam_received = -math.inf
        self._map_seen_identity = None
        self._map_received = -math.inf
        self._policy_map_id = None
        self._map_transition_blocked = False
        self.speed_zones = []
        self.declare_parameter("require_map_policy", False)
        self.declare_parameter("hardened_mode", False)
        self.hardened=bool(self.get_parameter("hardened_mode").value)
        sim = self.get_parameter('use_sim_time').value
        self.operating_mode = self.declare_parameter(
            'operating_mode', 'simulation' if sim else pi.PREVIEW).value
        self.odometry_mode = self.declare_parameter('odometry_mode', 'unknown').value
        self.autonomy_validated = self.declare_parameter('autonomy_validated', False).value
        self.physical = self.operating_mode == pi.PHYSICAL
        if self.operating_mode not in (pi.PHYSICAL, pi.PREVIEW, 'simulation') or sim != (self.operating_mode == 'simulation'):
            raise ValueError('Dashboard operating mode conflicts with clock')
        if self.physical:
            if not self.hardened:
                raise ValueError('Commissioning requires hardened control')
            self.commission_key = pi.launch_key()
            self.source_pub = self.create_publisher(String, pi.SOURCE, 1)
            self.commission_pub = self.create_publisher(String, pi.CHANNEL, 1)
        self._motion_intent=False
        self._last_checked_pose=None
        self._last_checked_stamp=None
        self._pose_discontinuity=False
        self._localizer_ok=False
        self._localizer_received=-math.inf
        self._pending_map=None
        self._slam_grid_digest=None
        self._verified_grid_digest=None
        self._guard_status={}
        self._guard_received=-math.inf
        self.declare_parameter('guard_status_topic','/motion_gateway/guard_status')
        self.declare_parameter("obstacle_hold_enabled", False)
        self.declare_parameter("obstacle_hold_timeout_s", 60.0)
        self.declare_parameter("obstacle_clear_dwell_s", 1.0)
        if self.get_parameter("obstacle_hold_enabled").value and (self.hardened or not self.get_parameter("use_sim_time").value):
            raise ValueError("Automatic obstacle resume is disabled in the hardened profile; legacy simulation only")
        self._obstacle_action = None
        self._obstacle_clear_since = None
        self._api_lease_active = False
        self._api_lease_time = -math.inf
        self.api_permission_pub = self.create_publisher(Bool, "/niihan/api/control_permitted", 10)
        self.intent_pub = self.create_publisher(Bool, "/niihan/api/motion_intent", 10)
        self.speed_policy_pub = self.create_publisher(String, "/niihan/api/speed_policy", 10)
        self.declare_parameter("robot_serial", "")
        self.declare_parameter("board_id", "")
        self.declare_parameter("front_camera_height_m", -1.0)
        self.declare_parameter("battery_topic", "/niihan/battery/state")
        state_dir = Path(os.environ.get("NIIHAN_API_STATE_DIR",
            str(Path.home() / ".local/share/niihan-dashboard")))
        self.mission_store = MissionStore(state_dir / "missions")
        self.dock_store = MissionStore(state_dir / "docks")
        self.capture_store = CaptureStore(state_dir / "captures")
        self.capture_generation = 0
        self.latest_capture = None
        self._alignment = None
        self._alignment_received = -math.inf

        self.image_generation = 0
        self.path_history = []
        self.pointcloud_data = []
        self.pc_generation = 0
        self.pointcloud_metadata = None
        self.last_pc_time = 0.0
        self._active_navigation = None
        self._next_request_id = 0
        self.navigation = {'state': 'IDLE', 'message': '', 'target': None}
        self.nav2_ready = False
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_vel_pub = self.create_publisher(Twist, '/niihan/cmd_vel/manual', 10)
        self.estop_pub = self.create_publisher(Bool, '/niihan/e_stop', latched)
        self.keepout_pub = self.create_publisher(OccupancyGrid, '/niihan/geofence_mask', latched)
        self.filter_info_pub = self.create_publisher(CostmapFilterInfo, '/niihan/geofence_filter_info', latched)
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/niihan/wheel/odom',
                                 self.wheel_odom_callback, qos_profile_sensor_data)
        self.telemetry['gnss'] = {'available': False, 'quality': 'unknown', 'satellite_count':None, 'hdop':None, 'vdop':None, 'lock':False, 'rtk_lock':False,'goal_verification_required':self.rtk_goal_verification}
        self.gnss_metrics_received=-math.inf;self.gnss_fix_received=-math.inf
        self.telemetry['hardware_health'] = {'ready': False, 'faults': ['waiting_for_supervisor']}
        self.create_subscription(NavSatFix, '/niihan/gnss/fix', self.gnss_callback, qos_profile_sensor_data)
        self.create_subscription(String, '/niihan/gnss/quality', self.gnss_quality_callback, 10)
        self.create_subscription(String, '/niihan/gnss/metrics', self.gnss_metrics_callback, 10)
        self.create_subscription(String, '/niihan/health', self.hardware_health_callback, 10)
        self._health_received = 0.0
        self.telemetry['slam'] = {'backend': 'unknown'}
        self.create_subscription(String, '/niihan/slam/status', self.slam_status_callback, 10)
        self.create_subscription(Imu, '/niihan/imu/data', self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched)
        self.create_subscription(PointCloud2, self.get_parameter('slam_cloud_topic').value, self.pointcloud_callback, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, qos_profile_sensor_data)
        self.create_subscription(String, '/robot_description', self.robot_description_callback, latched)
        self.create_subscription(Image, '/niihan/sensors/panoramic/front/image_raw', self.image_callback, qos_profile_sensor_data)
        self.create_subscription(BatteryState, self.get_parameter("battery_topic").value,
                                 self.battery_callback, qos_profile_sensor_data)
        self.create_subscription(String, "/niihan/gnss/alignment", self.alignment_callback, 10)
        self.create_subscription(String,"/niihan/localizer/status",self.localizer_status,10)
        if self.hardened:
            self.create_subscription(String,self.get_parameter("guard_status_topic").value,self.guard_status,10)
        self.create_subscription(CollisionMonitorState, "/niihan/collision_state", self.collision_callback, 10)
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._nav2_lifecycle = {name:{'client':self.create_client(GetState,'/'+name+'/get_state'), 'active':False, 'received':0., 'requested':0., 'future':None}
                                for name in ('controller_server','planner_server','bt_navigator','behavior_server','velocity_smoother','collision_monitor','smoother_server','waypoint_follower')}
        # A paused /clock must not freeze the manual watchdog or localization stop.
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.safety_loop, clock=self._steady_clock)
        self.create_timer(1.0, self.update_path_history, clock=self._steady_clock)
        self.check_nav2()

    @timed
    def joint_state_callback(self, msg):
        positions = {name:position for name,position in zip(msg.name,msg.position) if math.isfinite(position)}
        with self._state_lock:
            self.joint_state_json = json.dumps({'type':'joint_states','positions':positions})
            self.joint_state_generation += 1

    @timed
    def robot_description_callback(self, msg):
        from niihan_dashboard.robot_model import visual_model
        try:
            model_json = json.dumps(visual_model(msg.data))
            with self._state_lock:
                self.robot_model_json = model_json
                self.robot_model_generation += 1
        except (ValueError, TypeError) as exc:
            self.get_logger().error(f'Cannot display robot model: {exc}')

    @synchronized
    def check_nav2(self):
        now = time.monotonic()
        for state in self._nav2_lifecycle.values():
            if now-state['requested'] < 1.0:
                continue
            pending = state['future']
            if pending is not None and not pending.done():
                if now-state['requested'] <= 2.0:
                    continue
                pending.cancel()
            state['requested'] = now
            if state['client'].service_is_ready():
                future = state['client'].call_async(GetState.Request())
                state['future'] = future
                future.add_done_callback(lambda f, s=state:self._nav2_state_result(f,s))
            else:
                state['active'] = False
        self.nav2_ready = self.nav_to_pose_client.server_is_ready() and all(
            state['active'] and now-state['received'] < 3.0 for state in self._nav2_lifecycle.values())
        return self.nav2_ready

    @synchronized
    def _nav2_state_result(self, future, state):
        if state['future'] is not future:
            return
        try:
            response = future.result()
            state['active'] = response is not None and response.current_state.id == 3
        except Exception:
            state['active'] = False
        state['received'] = time.monotonic()
        state['future'] = None

    @timed
    def pointcloud_callback(self, msg):
        now = time.monotonic()
        if now - self.last_pc_time < 0.2:
            return
        # Pair the rendered cloud with TF at its own timestamp, never latest TF.
        try:
            transform = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame,
                                                       rclpy.time.Time.from_msg(msg.header.stamp))
            if msg.header.frame_id != self.global_frame:
                self.get_logger().warning('Display cloud must be in '+self.global_frame)
                return
            t = transform.transform.translation; q = transform.transform.rotation
            roll,pitch,yaw = euler_from_quaternion(q.x,q.y,q.z,q.w)
            pose = {'x':t.x,'y':t.y,'z':t.z,'yaw':yaw,'roll':roll,'pitch':pitch}
            if not all(math.isfinite(v) for v in pose.values()):return
        except TransformException:
            return
        self.last_pc_time = now
        import sensor_msgs_py.point_cloud2 as pc2
        stride = max(3, math.ceil(msg.width * msg.height / 10000))
        try:
            # Select the display budget before Python conversion. Walking every
            # voxel here starves TF and the safety timer as the 3D map grows.
            selected = pc2.read_points(msg, field_names=('x', 'y', 'z'),
                                       uvs=np.arange(0, msg.width * msg.height, stride))
            xyz = np.column_stack([selected[name] for name in ('x', 'y', 'z')])
            points = xyz[np.isfinite(xyz).all(axis=1)].ravel().tolist()
        except (ValueError, AssertionError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'Ignoring invalid display cloud: {exc}')
            return
        with self._state_lock:
            self.pointcloud_data = points
            self.pointcloud_metadata = {'frame_id':msg.header.frame_id,'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,'pose_stamp':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,'pose':pose}
            self.pc_generation += 1

    @synchronized
    def wheel_odom_callback(self, msg):
        """Record fresh independent motion feedback; never infer stopped from stale data."""
        twist = msg.twist.twist
        linear_x, linear_y, angular_z = (
            float(twist.linear.x), float(twist.linear.y), float(twist.angular.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not all(math.isfinite(v) for v in (linear_x, linear_y, angular_z, stamp)):
            return
        if getattr(self, 'physical', False) and (not pi.frame_ok('/niihan/wheel/odom', msg)
                or not -.05 <= self.get_clock().now().nanoseconds / 1e9 - stamp <= .5):
            self._wheel_motion = None
            return
        if stamp <= self._wheel_stamp:
            return
        self._wheel_stamp = stamp
        self._wheel_received = time.monotonic()
        self._wheel_motion = {
            'linear_x': linear_x, 'linear_y': linear_y, 'angular_z': angular_z
        }

    @synchronized
    def odom_callback(self, msg):
        self.telemetry['velocity'].update(linear_x=msg.twist.twist.linear.x,
                                          linear_y=msg.twist.twist.linear.y,
                                          angular_z=msg.twist.twist.angular.z)

    def _update_pose_from_tf(self):
        now = self.get_clock().now().nanoseconds / 1e9
        steady_now = time.monotonic()
        self.pose_valid = False
        localization = self.telemetry['localization']
        localization.update(health='UNAVAILABLE', confidence=None, age=None)
        if self.timing_diagnostics:
            localization['timing'] = 'UNAVAILABLE'
        clock_reset = self._last_ros_time is not None and now < self._last_ros_time - self.pose_future_tolerance
        self._last_ros_time = now
        try:
            transform = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame, rclpy.time.Time())
            stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
            age = now - stamp
            localization['age'] = age
            if self.timing_diagnostics:
                localization['timing'] = 'INVALID'
            if stamp != self._last_tf_stamp:
                self._last_tf_stamp = stamp
                self._last_tf_advance = steady_now
            frozen = self._last_tf_advance is None or steady_now - self._last_tf_advance > self.pose_freeze_timeout
            if clock_reset or now <= 0 or stamp <= 0 or age > self.pose_max_age or age < -self.pose_future_tolerance or frozen:
                localization['health'] = 'STALE'
                return False
            translation = transform.transform.translation
            q = transform.transform.rotation
            values = (translation.x, translation.y, translation.z, q.x, q.y, q.z, q.w)
            if not all(math.isfinite(value) for value in values) or sum(v * v for v in values[3:]) < 1e-12:
                return False
            roll, pitch, yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
            if getattr(self,'hardened',False):
                current=(translation.x,translation.y,yaw)
                if self._last_checked_stamp is not None and stamp != self._last_checked_stamp:
                    dt=stamp-self._last_checked_stamp
                    if not pose_continuous(self._last_checked_pose,current,dt,.25+.3*max(0.,dt),.3+.6*max(0.,dt)):
                        self._pose_discontinuity=True
                self._last_checked_pose=current
                self._last_checked_stamp=stamp
                if self._pose_discontinuity:
                    localization["health"]="POSE_DISCONTINUITY"
                    return False
            self.telemetry['pose'].update(x=translation.x, y=translation.y, z=translation.z, yaw=yaw,roll=roll,pitch=pitch)
            localization.update(health='OK', confidence=None)
            if self.timing_diagnostics:
                # Display-only early warning. The original validity tests above own the stop.
                localization['timing'] = 'DELAYED' if age > self.pose_max_age / 2 else 'OK'
            self.pose_valid = True
            return True
        except Exception:
            return False

    @synchronized
    def gnss_callback(self, msg):
        self.gnss_fix_received=time.monotonic()
        valid = msg.status.status >= 0 and all(math.isfinite(value) for value in (msg.latitude, msg.longitude, msg.altitude))
        self.telemetry['gnss'].update(available=valid, latitude=msg.latitude if valid else None,
                                      longitude=msg.longitude if valid else None, altitude=msg.altitude if valid else None,
                                      covariance=list(msg.position_covariance), stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)

    @synchronized
    def rtk_pose_callback(self,msg):
        if msg.header.frame_id!=self.global_frame:return
        p=msg.pose.pose.position
        cov=np.asarray(msg.pose.covariance).reshape(6,6)[:3,:3]
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z)) or not np.isfinite(cov).all():return
        if np.linalg.eigvalsh((cov+cov.T)/2).min()<0 or not 0<max(cov[0,0],cov[1,1])<=.05**2 or not 0<cov[2,2]<=.10**2:return
        self.rtk_pose={'x':p.x,'y':p.y,'z':p.z,'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec/1e9}
        self.rtk_received=time.monotonic()
        self.telemetry['gnss']['map_pose']=self.rtk_pose.copy()
        if self._active_navigation and self._active_navigation.get('target'):
            target=self._active_navigation['target']
            self.navigation.update(xyz_error_m=math.dist([self.rtk_pose[a] for a in ('x','y','z')],[target[a] for a in ('x','y','z')]),verification_source='RTK')

    def _rtk_ready(self):
        pose=getattr(self,'rtk_pose',None)
        if pose is None:return False
        if self.telemetry.get('gnss',{}).get('rtk_lock') is not True or time.monotonic()-self.gnss_metrics_received>1.:return False
        age=self.get_clock().now().nanoseconds/1e9-pose['stamp']
        return time.monotonic()-self.rtk_received<self.rtk_wall_timeout and -.05<=age<=.5

    @synchronized
    def gnss_metrics_callback(self,msg):
        try:
            data=json.loads(msg.data)
            if not isinstance(data,dict):return
            allowed=('satellite_count','hdop','vdop','lock','rtk_lock','quality','horizontal_accuracy_m','vertical_accuracy_m','simulation','timestamp_source','stamp')
            self.telemetry['gnss'].update({k:data[k] for k in allowed if k in data})
            self.gnss_metrics_received=time.monotonic()
        except (ValueError,TypeError):return

    @synchronized
    def gnss_quality_callback(self, msg):
        self.telemetry['gnss']['quality'] = msg.data

    @synchronized
    def slam_status_callback(self, msg):
        try:
            status = json.loads(msg.data)
            if not isinstance(status, dict):
                return
            identity = status.get("map_id")
            if identity and self._slam_identity and identity != self._slam_identity:
                self._trigger_estop("Map identity changed; revalidate mission and operating area.")
                self.map_data = None
                self._map_info = None
                self._map_geometry = None
                # Keep the old mission until asynchronous cancellation finishes.
                # Do not silently remove restrictions or authorize a new coordinate frame.
                self._policy_map_id = None
                self._map_transition_blocked = True
            self._slam_identity = identity
            self._slam_received = time.monotonic()
            self.telemetry['slam'] = status
            if self.hardened:
                self._slam_grid_digest=status.get("grid_sha256")
                self._match_pending_map()
        except (ValueError, TypeError):
            pass

    @synchronized
    def guard_status(self,msg):
        try:
            data=json.loads(msg.data)
            if not isinstance(data,dict) or not all(isinstance(data.get(k),bool) for k in
                                                    ("latched","enabled","prerequisites","intent")):
                raise ValueError("Invalid guard status")
            self._guard_status=data
            self._guard_received=time.monotonic()
        except (ValueError,TypeError):
            self._guard_status={}
            self._guard_received=-math.inf

    @synchronized
    def request_hardware(self, action, map_id):
        if not self.physical or action not in ('arm_hardware', 'reset_hardware_guard'):
            return None, 'Hardware commissioning only'
        guard = self._guard_status
        ticket = guard.get('challenge')
        if (not ticket or guard.get('operating_mode') != pi.PHYSICAL
                or time.monotonic()-self._guard_received > .5):
            return None, 'Waiting for fresh commissioning gateway status'
        if (not self._api_lease_active or time.monotonic()-self._api_lease_time > .5
                or not self._policy_ready() or map_id != self._active_map_id()
                or self._active_navigation is not None or self.safety_manager.estop_active
                or not self.pose_valid or not self.check_nav2() or self._motion_intent
                or guard['intent'] or guard['enabled'] or not guard['prerequisites']
                or not guard.get('stationary') or time.monotonic()-self._health_received > .5
                or not self.telemetry['hardware_health'].get('ready')):
            return None, 'Require lease, approved map, Nav2, clear stop, stationary wheels and all checks'
        if guard['latched'] != (action == 'reset_hardware_guard'):
            return None, 'Reset a latched guard first. Arming is a separate action.'
        signed = pi.packet(self.commission_key, action, ticket, map_id, time.monotonic())
        self.commission_pub.publish(String(data=signed))
        return ticket, ''

    def _guard_ready(self):
        if getattr(self, 'physical', False) and self._guard_status.get('state') != 'armed':
            return False
        return (time.monotonic()-self._guard_received<=.5
                and self._guard_status.get("enabled") is True
                and self._guard_status.get("latched") is False
                and self._guard_status.get("prerequisites") is True)

    @synchronized
    def localizer_status(self,msg):
        try:
            data=json.loads(msg.data)
            self._localizer_ok=(data.get("accepted") is True and
                math.isfinite(float(data["rmse_m"])) and math.isfinite(float(data["overlap"])))
            self._localizer_received=time.monotonic()
        except (ValueError,TypeError,KeyError,AttributeError):
            self._localizer_ok=False

    @synchronized
    def hardware_health_callback(self, msg):
        try:
            status = json.loads(msg.data)
        except (ValueError, TypeError):
            status = None
        if isinstance(status, dict) and isinstance(status.get("ready"), bool):
            self._health_received = time.monotonic()
            self.telemetry['hardware_health'] = status
        else:
            self._health_received = -math.inf
            self.telemetry['hardware_health'] = {"ready": False, "faults": ["invalid_health_message"]}

    @synchronized
    def imu_callback(self, msg):
        self.telemetry['imu'].update(ax=msg.linear_acceleration.x, ay=msg.linear_acceleration.y,
                                     az=msg.linear_acceleration.z, wx=msg.angular_velocity.x,
                                     wy=msg.angular_velocity.y, wz=msg.angular_velocity.z)

    @synchronized
    def map_callback(self, msg):
        if msg.header.frame_id != self.global_frame or msg.info.resolution <= 0:
            self.get_logger().warning('Ignoring occupancy grid with invalid frame or resolution.')
            return
        if len(msg.data) != msg.info.width * msg.info.height:
            self.get_logger().warning('Ignoring occupancy grid with inconsistent dimensions.')
            return
        q = msg.info.origin.orientation
        _, _, yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        if self.hardened:
            try:
                digest=grid_fingerprint(msg.header.frame_id,msg.info.width,msg.info.height,
                    msg.info.resolution,(msg.info.origin.position.x,msg.info.origin.position.y,yaw),msg.data)
            except (ValueError,TypeError,OverflowError):
                self._map_received=-math.inf
                return
            self._pending_map=(msg,yaw,digest,time.monotonic())
            self._match_pending_map()
            return
        self._accept_map(msg,yaw)

    def _match_pending_map(self):
        if not self._pending_map or not self._slam_identity:
            return
        msg,yaw,digest,received=self._pending_map
        now=time.monotonic()
        if digest==self._slam_grid_digest and now-received<=2.0 and now-self._slam_received<=2.0:
            self._verified_grid_digest=digest
            self._pending_map=None
            self._accept_map(msg,yaw)

    def _accept_map(self,msg,yaw):
        self.map_generation += 1
        self._map_seen_identity = self._slam_identity
        self._map_received = time.monotonic()
        self.map_data = {'type': 'map', 'frame_id': msg.header.frame_id,
                         'revision': self.map_generation, 'map_id': self._map_seen_identity,
                         'grid_sha256': self._verified_grid_digest if self.hardened else None,
                         'width': msg.info.width, 'height': msg.info.height,
                         'resolution': msg.info.resolution,
                         'origin': {'x': msg.info.origin.position.x, 'y': msg.info.origin.position.y, 'yaw': yaw},
                         'data': list(msg.data)}
        geometry = (msg.info.width, msg.info.height, msg.info.resolution,
                    msg.info.origin.position.x, msg.info.origin.position.y, yaw)
        self._map_info = copy.deepcopy(msg.info)
        if geometry != self._map_geometry:
            self._map_geometry = geometry
            self._publish_keepout()

    def _publish_keepout(self):
        if self._map_info is None:
            return
        mask = OccupancyGrid()
        mask.header.frame_id = self.global_frame
        mask.header.stamp = self.get_clock().now().to_msg()
        mask.info = copy.deepcopy(self._map_info)
        mask.data = self.geofence_manager.keepout_mask(*self._map_geometry, self.geofence_margin)
        self.keepout_pub.publish(mask)
        info = CostmapFilterInfo()
        info.header = copy.deepcopy(mask.header)
        info.type = 0
        info.filter_mask_topic = '/niihan/geofence_mask'
        info.base = 0.0
        info.multiplier = 1.0
        self.filter_info_pub.publish(info)

    def _active_map_id(self):
        if self.hardened and not self._verified_grid_digest:
            return None
        if (time.monotonic() - self._slam_received <= 3.0 and time.monotonic() - self._map_received <= 3.0
                and self._map_info is not None
                and self._map_seen_identity == self._slam_identity):
            return self._slam_identity
        return None

    def _requires_map_policy(self):
        return self._map_transition_blocked or bool(self.get_parameter("require_map_policy").value)

    def _policy_ready(self):
        map_id = self._active_map_id()
        return bool(map_id and self._policy_map_id == map_id and not self._map_transition_blocked
                    and not (self.hardened and self._pose_discontinuity))

    @synchronized
    def publish_api_permission(self, leased):
        self._api_lease_active = bool(leased)
        self._api_lease_time = time.monotonic()
        holding = self._active_navigation is not None and self._active_navigation.get("obstacle_hold") is not None
        ready = bool(leased and self._policy_ready() and not holding)
        if self.hardened:
            ready = bool(leased and self._policy_ready() and not self.safety_manager.estop_active
                         and self.pose_valid and self.check_nav2()
                         and (self.telemetry["slam"].get("mode")!="saved-map localization" or
                              (self._localizer_ok and time.monotonic()-self._localizer_received<=1.5)))
            op=self._active_navigation
            manual=self.safety_manager.mode=="MANUAL" and self.safety_manager.can_move() and op is None
            auto=(self.safety_manager.mode=="AUTO" and op is not None and not any(op.get(key) for key in
                  ("paused","pausing","cancelling","arrival_pending","capture_pending")) and not holding)
            authorized_auto = auto and (not getattr(self, 'physical', False) or
                                        (self.autonomy_validated and op.get('handle') is not None))
            self._motion_intent=bool(ready and (manual or authorized_auto))
            if getattr(self, 'physical', False):
                source = ('manual' if manual else 'auto') if self._motion_intent else 'idle'
                self.source_pub.publish(String(data=source))
            self.intent_pub.publish(Bool(data=self._motion_intent))
        self.api_permission_pub.publish(Bool(data=ready))
        if ready:
            self.speed_policy_pub.publish(String(data=json.dumps(
                {"map_id": self._policy_map_id, "zones": self.speed_zones,
                 "boundary":self.geofence_manager.polygon,
                 "no_go_zones":[zone.polygon for zone in self.geofence_manager.no_go_zones]}, allow_nan=False)))

    @synchronized
    def collision_callback(self, msg):
        action = int(msg.action_type)
        if action == 0:
            if self._obstacle_action != 0:
                self._obstacle_clear_since = time.monotonic()
        else:
            self._obstacle_clear_since = None
        self._obstacle_action = action
        if self.hardened and action == 1 and not self.safety_manager.estop_active:
            self._trigger_estop("Critical obstacle: explicit operator review and reset required.")

    @synchronized
    def alignment_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            self._alignment = data
            self._alignment_received = time.monotonic()
        except (ValueError, TypeError):
            self._alignment = None

    def _gps_alignment(self):
        data = self._alignment
        map_id = self._active_map_id()
        if (not data or not map_id or data.get("map_id") != map_id
                or data.get("calibrated") is not True
                or data.get("environment_id") != self.telemetry["slam"].get("environment_id")
                or time.monotonic() - self._alignment_received > 3.0
                or (data.get("source_simulation") is True and not self.get_parameter("use_sim_time").value)):
            return {"available": False}
        try:
            datum = [float(v) for v in data["datum"]]
            translation = [float(v) for v in data["map_translation"]]
            yaw = float(data["map_yaw"])
            if (len(datum) != 3 or len(translation) != 3
                    or not all(math.isfinite(v) for v in datum + translation + [yaw])
                    or abs(datum[0]) > 90 or abs(datum[1]) > 180):
                return {"available": False}
        except (ValueError, TypeError, KeyError, OverflowError):
            return {"available": False}
        return {"available": True, "map_id": map_id, "datum": datum,
                "map_translation": translation, "map_yaw": yaw,
                "source_simulation": data.get("source_simulation")}

    @synchronized
    def get_capture_snapshot(self):
        return self.capture_generation, json.dumps(self.latest_capture) if self.latest_capture else None

    @synchronized
    def battery_callback(self, msg):
        self._battery = (float(msg.percentage), int(msg.power_supply_status),
                         msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9)
        self._battery_received = time.monotonic()

    def _battery_status(self):
        if self._battery is None:
            return battery_payload(float("nan"), 0, False)
        percentage, status, stamp = self._battery
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        return battery_payload(percentage, status, stamp > 0 and -.1 <= age <= 5.0
                               and time.monotonic() - self._battery_received <= 5.0)

    def _robot_info(self):
        height = float(self.get_parameter("front_camera_height_m").value)
        return {"robot_serial": self.get_parameter("robot_serial").value or None,
                "board_id": self.get_parameter("board_id").value or None,
                "cameras": [{"name": "front", "direction": "front",
                             "mounting_height_m": height if math.isfinite(height) and height >= 0 else None,
                             "connected": time.monotonic() - self._image_received < 2.0}]}

    @synchronized
    def get_camera_snapshot(self):
        if not self.latest_image:
            return self.image_generation, None
        return self.image_generation, json.dumps({"type": "camera", "image": self.latest_image,
                                                  **self.camera_metadata,
                                                  "frame_fresh": time.monotonic() - self._image_received <= 1.0})

    @timed
    def image_callback(self, msg):
        try:
            cv_image = cv2.rotate(self.cv_bridge.imgmsg_to_cv2(msg, 'bgr8'), cv2.ROTATE_180)
            result, encoded = cv2.imencode('.jpg', cv_image, [int(cv2.IMWRITE_JPEG_QUALITY), 50])
            if result:
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
                metadata = {"camera_name": "front", "frame_id": msg.header.frame_id,
                            "stamp": stamp, "pose_valid": False, "pose": None}
                if stamp > 0:
                    try:
                        t = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame,
                            rclpy.time.Time.from_msg(msg.header.stamp)).transform
                        p, q = t.translation, t.rotation
                        roll, pitch, yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
                        values = [p.x, p.y, p.z, roll, pitch, yaw]
                        if all(math.isfinite(v) for v in values):
                            metadata.update(pose_valid=True, pose=dict(zip(
                                ("x", "y", "z", "roll", "pitch", "yaw"), values)))
                    except TransformException:
                        pass
                with self._state_lock:
                    self.latest_image = base64.b64encode(encoded).decode('utf-8')
                    self.camera_metadata = metadata
                    self._image_received = time.monotonic()
                    self.image_generation += 1
        except Exception as exc:
            self.get_logger().error(f'Image conversion error: {exc}')

    @synchronized
    def update_path_history(self):
        self.check_nav2()
        if self.pose_valid:
            self.path_history.append({key: self.telemetry['pose'][key] for key in ('x', 'y')})
            self.path_history = self.path_history[-300:]

    def _publish_estop(self, active):
        message = Bool()
        message.data = active
        self.estop_pub.publish(message)

    def _stop_navigation(self, message, failed=False):
        operation = self._active_navigation
        if operation is not None:
            was_paused = operation.get('paused', False)
            operation.update(cancelling=True, pausing=False, paused=False)
            operation['failure'] = failed
            if operation['kind'] == 'mission':
                self.mission_manager.cancel_mission()
                if failed:
                    self.mission_manager.state = 'FAILED'
                    self.mission_manager.waypoints[operation['index']]['status'] = 'FAILED'
                self.mission_manager.message = message
            handle = operation.get('handle')
            if handle is not None and not operation.get('cancel_sent'):
                operation['cancel_sent'] = True
                try:
                    handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().error(f'Could not send action cancellation: {exc}')
            self.navigation.update(state='FAILED' if failed else 'CANCELLED', message=message)
            if was_paused or operation.get('arrival_pending') or operation.get('capture_pending'):
                self._finish_navigation(operation, 'FAILED' if failed else 'CANCELLED', message)
        self.cmd_vel_pub.publish(Twist())

    def _trigger_estop(self, message):
        self.safety_manager.trigger_estop()
        self._publish_estop(True)
        self._stop_navigation(message, failed=True)
        self.get_logger().error(message)

    @synchronized
    def safety_loop(self):
        gnss=self.telemetry['gnss'];now=time.monotonic()
        gnss['fresh']=now-self.gnss_fix_received<1.0 and now-self.gnss_metrics_received<1.0
        stamp=gnss.get('stamp')
        if not isinstance(stamp,(int,float)) or not -.05<=self.get_clock().now().nanoseconds/1e9-stamp<=1.:gnss['fresh']=False
        if not gnss['fresh']:
            gnss.update(lock=False,rtk_lock=False,hdop=None,vdop=None,satellite_count=None)
        valid = self._update_pose_from_tf()
        pose = self.telemetry['pose']
        if getattr(self,'rtk_goal_verification',False) and self._active_navigation and not self._rtk_ready():
            self._trigger_estop('Fresh, calibrated RTK-fixed position lost; navigation stopped.')
        if not self.safety_manager.estop_active:
            if self._requires_map_policy() and not self._policy_ready():
                self._trigger_estop("Map policy is stale or not approved; motion inhibited.")
            elif (self.hardened or self._active_navigation is not None) and self.get_parameter("require_health").value and (
                    now-self._health_received>2.0 or not self.telemetry["hardware_health"].get("ready", False)):
                self._trigger_estop("Required health lost during navigation.")
            elif self.hardened and (self._active_navigation is not None or
                    (self.safety_manager.mode=="MANUAL" and self.safety_manager.can_move())) and not self._guard_ready():
                self._trigger_estop("Motion gateway not armed or fault latched.")
            elif self.hardened and self.telemetry["slam"].get("mode")=="saved-map localization" and (
                    not self._localizer_ok or now-self._localizer_received>1.5):
                self._trigger_estop("Saved-map registration unavailable.")
            elif not valid and (self._active_navigation is not None or
                              (self.geofence_manager.enabled and self.safety_manager.can_move())):
                self._trigger_estop('Localization unavailable or stale. Navigation stopped.')
            elif valid and not self.geofence_manager.is_robot_inside(pose['x'], pose['y'], self.geofence_margin):
                self._trigger_estop('GEOFENCE BREACH: robot footprint reached the geofence boundary.')
        if self.safety_manager.estop_active:
            self.cmd_vel_pub.publish(Twist())
        elif self.safety_manager.mode == 'MANUAL' and not self.safety_manager.can_move():
            self.cmd_vel_pub.publish(Twist())
        self._check_arrival()
        self._check_capture()
        self._check_obstacle_hold()

    @staticmethod
    def _response(action, success, message):
        return {'type': 'mission_write_response' if action == 'write_mission' else 'command_response',
                'action': action, 'success': success, 'message': message}

    @synchronized
    def process_command(self, cmd_data):
        if not isinstance(cmd_data, dict):
            return self._response(None, False, 'Command must be a JSON object.')
        action = cmd_data.get('action')
        try:
            return self._process_command(action, cmd_data)
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            return self._response(action, False, str(exc))

    def _process_command(self, action, data):
        if getattr(self, 'physical', False) and not self.autonomy_validated and (
                action in ('start_mission', 'resume_mission', 'return_to_dock', 'nav_goal')
                or (action == 'set_mode' and data.get('mode') == 'AUTO')):
            return self._response(action, False, 'AUTO requires site validation. Supervised manual only.')
        if action in ('joystick', 'nav_goal', 'start_mission', 'resume_mission', 'return_to_dock') and self.get_parameter('require_health').value:
            if time.monotonic() - self._health_received > 2.0 or not self.telemetry.get('hardware_health', {}).get('ready', False):
                return self._response(action, False, 'Motion inhibited: required sensor/drive health is unavailable.')
        if self.hardened and action in ("joystick","nav_goal","start_mission","resume_mission","return_to_dock") and not self._guard_ready():
            return self._response(action,False,"Gateway disarmed. Review guard status and recover while idle.")
        if action == "get_robot_info":
            return {"type": "robot_info", **self._robot_info()}
        if action == "get_gps_alignment":
            return {"type": "gps_alignment", **self._gps_alignment()}
        if action == "get_capture":
            return self.capture_store.read(data.get("capture_id"))
        if action == "get_map":
            if not self._active_map_id():
                return self._response(action, False, "Fresh map identity unavailable")
            return copy.deepcopy(self.map_data)
        if self._requires_map_policy():
            if action in ("clear_estop", "joystick", "nav_goal", "start_mission", "resume_mission", "return_to_dock"):
                if not self._policy_ready() or data.get("map_id") != self._active_map_id():
                    return self._response(action, False, "Confirm the active map policy and include map_id")
            if action in ("set_geofence", "clear_geofence", "add_waypoint", "update_waypoint",
                          "delete_waypoint", "reorder_waypoint", "clear_mission", "write_mission"):
                if not self._active_map_id() or data.get("map_id") != self._active_map_id():
                    return self._response(action, False, "Command map_id must match the active map")
            if action in ("set_geofence", "clear_geofence") and not self.safety_manager.estop_active:
                return self._response(action, False, "Assert software stop before policy editing")
        if action == "return_to_dock":
            map_id = self._active_map_id()
            if not map_id or data.get("map_id") != map_id:
                return self._response(action, False, "Fresh matching map ID required")
            record = self.dock_store.load(data.get("dock_id"), map_id)
            wp = record["waypoints"][0]
            success, message = self.send_nav_goal(wp["x"], wp["y"], None, wp["z"])
            return self._response(action, success, message + " (approach pose only; no charging confirmation)")
        if action in ("save_mission", "load_mission", "set_no_go_zones", "set_speed_zones",
                      "confirm_map_policy", "reset_map_policy", "set_dock", "set_waypoint_capture"):
            if self._active_navigation is not None:
                return self._response(action, False, "Cancel navigation before editing stored plans")
            map_id = self._active_map_id()
            if not map_id or data.get("map_id") != map_id:
                return self._response(action, False, "Command map_id must match the fresh active map")
            if self._map_transition_blocked and action not in ("reset_map_policy", "load_mission"):
                return self._response(action, False, "Reset or restore the changed map policy first")
            if action != "save_mission" and not self.safety_manager.estop_active:
                return self._response(action, False, "Assert software stop before policy editing")
            if action == "set_dock":
                wp = self.mission_manager._coordinates(data.get("x"), data.get("y"), data.get("z"), None)
                valid, message = self.geofence_manager.is_valid_mission([wp], margin=self.geofence_margin)
                if not valid:
                    raise ValueError(message)
                self.dock_store.save(data.get("dock_id"), map_id, [wp], {})
                return self._response(action, True, "Map-bound dock approach saved")
            if action == "set_waypoint_capture":
                self.mission_manager._ensure_editable()
                wp = next((w for w in self.mission_manager.waypoints if w["id"] == data.get("id")), None)
                if wp is None:
                    raise ValueError("Waypoint not found")
                if data.get("enabled") is False:
                    wp.pop("capture", None)
                else:
                    wp["capture"] = capture_spec(data)
                self.mission_manager._edited()
                return self._response(action, True, "Waypoint capture updated")
            if action == "confirm_map_policy":
                if self._map_transition_blocked:
                    return self._response(action, False, "Reset or restore the map policy before confirmation")
                if not self.geofence_manager.enabled or not self.geofence_manager.polygon:
                    return self._response(action, False, "An approved site boundary is required")
                if not self._update_pose_from_tf():
                    return self._response(action, False, "Fresh map pose required")
                valid, message = self.geofence_manager.is_valid_mission(
                    self.mission_manager.waypoints, self.telemetry["pose"], self.geofence_margin)
                if not valid:
                    return self._response(action, False, message)
                if self.hardened:
                    validate_operating_area(self.geofence_manager.polygon,
                        [zone.polygon for zone in self.geofence_manager.no_go_zones])
                self._publish_keepout()
                self._policy_map_id = map_id
                return self._response(action, True, "Map policy confirmed; clear stop explicitly")
            if action == "reset_map_policy":
                self.mission_manager.cancel_mission()
                self.mission_manager.clear_mission()
                self.geofence_manager.clear_geofence()
                self.geofence_manager.set_no_go_zones([])
                self.speed_zones = []
                self._policy_map_id = None
                self._map_transition_blocked = False
                self._publish_keepout()
            elif action == "save_mission":
                if self._map_transition_blocked:
                    return self._response(action, False, "Cannot save an old map's plan under a new map ID")
                self.mission_store.save(data.get("name"), map_id,
                    copy.deepcopy(self.mission_manager.waypoints),
                    {**self.geofence_manager.get_status(), "speed_zones": self.speed_zones})
            elif action == "load_mission":
                record = self.mission_store.load(data.get("name"), map_id)
                fence = GeofenceManager()
                polygon = record["geofence"].get("polygon", [])
                if polygon:
                    valid, message = fence.set_geofence(polygon)
                    if not valid:
                        raise ValueError(message)
                fence.set_no_go_zones(record["geofence"].get("no_go_zones", []))
                mission = MissionManager(geofence_manager=fence)
                for wp in record["waypoints"]:
                    mission.add_waypoint(wp["x"], wp["y"], wp["z"], None)
                    if "capture" in wp:
                        mission.waypoints[-1]["capture"] = capture_spec(wp["capture"])
                valid, message = fence.is_valid_mission(mission.waypoints, margin=self.geofence_margin)
                if not valid:
                    raise ValueError(message)
                speed_zones = validate_zones(record["geofence"].get("speed_zones", []))
                self.geofence_manager = fence
                self.safety_manager.geofence_manager = fence
                self.mission_manager = mission
                self.speed_zones = speed_zones
                self._policy_map_id = None
                self._map_transition_blocked = False
                self._publish_keepout()
            elif action == "set_speed_zones":
                self.speed_zones = validate_zones(data.get("zones"))
                self._policy_map_id = None
            else:
                self.geofence_manager.set_no_go_zones(data.get("polygons"))
                self._policy_map_id = None
                self._publish_keepout()
                if self.mission_manager.state == "READY":
                    self.mission_manager._edited()
            return self._response(action, True, "Applied; stored missions require write/start after reload")
        if action == 'estop':
            self._trigger_estop('E-stop activated by operator.')
        elif action == 'clear_estop':
            if self._active_navigation is not None:
                return self._response(action, False, 'Waiting for Nav2 cancellation; e-stop remains active.')
            if not self._update_pose_from_tf():
                return self._response(action, False, 'Fresh map-frame localization is required to clear e-stop.')
            pose = self.telemetry['pose']
            if not self.geofence_manager.is_robot_inside(pose['x'], pose['y'], self.geofence_margin):
                return self._response(action, False, 'Robot footprint is outside the usable geofence area.')
            if self.hardened:
                wheel=self._wheel_motion
                if (time.monotonic()-self._health_received>2.0 or not self.telemetry['hardware_health'].get('ready')
                        or not self.check_nav2() or wheel is None or time.monotonic()-self._wheel_received>.5
                        or math.hypot(wheel['linear_x'],wheel['linear_y'])>.02 or abs(wheel['angular_z'])>.02):
                    return self._response(action,False,'Fresh health, active Nav2 and stationary wheel feedback required')
                self.safety_manager.last_command_time=0.0
            self.safety_manager.clear_estop()
            self._publish_estop(False)
        elif action == 'set_mode':
            mode = data.get('mode')
            if mode not in ('MANUAL', 'AUTO'):
                raise ValueError('Mode must be MANUAL or AUTO.')
            if mode != self.safety_manager.mode:
                self._stop_navigation('Mode changed; navigation cancelled.')
            self.safety_manager.set_mode(mode)
        elif action == 'joystick':
            linear = float(data.get('linear_x', 0.0))
            angular = float(data.get('angular_z', 0.0))
            if not math.isfinite(linear) or not math.isfinite(angular):
                raise ValueError('Velocity must be finite.')
            if self.geofence_manager.enabled and not self._update_pose_from_tf():
                return self._response(action, False, 'Fresh localization is required while geofencing is enabled.')
            pose = self.telemetry['pose']
            if not self.geofence_manager.is_robot_inside(pose['x'], pose['y'], self.geofence_margin):
                self._trigger_estop('GEOFENCE BREACH: manual command rejected.')
            if not self.safety_manager.validate_manual_command():
                return self._response(action, False, 'Manual command blocked by mode or e-stop.')
            msg = Twist()
            msg.linear.x, msg.angular.z = linear, angular
            self.cmd_vel_pub.publish(msg)
            return None
        elif action == 'nav_goal':
            coords = self.mission_manager._coordinates(data.get('x'), data.get('y'), data.get('z', self.telemetry['pose']['z']), yaw=None)
            success, message = self.send_nav_goal(coords['x'], coords['y'], None, coords['z'])
            return self._response(action, success, message)
        elif action in ('add_waypoint', 'update_waypoint', 'delete_waypoint', 'reorder_waypoint', 'clear_mission', 'write_mission'):
            if self._active_navigation is not None:
                raise ValueError('Cancel navigation and wait for cancellation before editing a mission.')
            if action == 'add_waypoint':
                self.mission_manager.add_waypoint(data.get('x'), data.get('y'), data.get('z', self.telemetry['pose']['z']), None)
            elif action == 'update_waypoint':
                self.mission_manager.update_waypoint(data.get('id'), data.get('x'), data.get('y'), data.get('z', self.telemetry['pose']['z']), None)
            elif action == 'delete_waypoint':
                self.mission_manager.delete_waypoint(data.get('id'))
            elif action == 'reorder_waypoint':
                self.mission_manager.reorder_waypoint(data.get('id'), data.get('direction'))
            elif action == 'clear_mission':
                self.mission_manager.clear_mission()
            else:
                if not self.check_nav2():
                    return self._response(action, False, 'Nav2 NavigateToPose action unavailable.')
                valid, message = self.geofence_manager.is_valid_mission(self.mission_manager.waypoints, margin=self.geofence_margin)
                if not valid:
                    return self._response(action, False, message)
                return self._response(action, *self.mission_manager.write_mission())
        elif action == 'start_mission':
            return self._response(action, *self.send_waypoints(data.get('repeat', 1)))
        elif action == 'pause_mission':
            return self._response(action, *self.pause_mission())
        elif action == 'resume_mission':
            return self._response(action, *self.resume_mission())
        elif action == 'cancel_mission':
            self._stop_navigation('Navigation cancelled by operator.')
            if self._active_navigation is None:
                self.mission_manager.cancel_mission()
        elif action in ('set_geofence', 'clear_geofence'):
            if self._active_navigation is not None:
                raise ValueError('Cancel navigation before changing the geofence.')
            if action == 'set_geofence':
                success, message = self.geofence_manager.set_geofence(data.get('polygon', []))
                if not success:
                    return self._response(action, False, message)
            else:
                self.geofence_manager.clear_geofence()
            self._policy_map_id = None
            self._publish_keepout()
            if self.mission_manager.state == 'READY':
                self.mission_manager._edited()
        else:
            return self._response(action, False, 'Unknown command.')
        return self._response(action, True, action.replace('_', ' ').capitalize() + ' applied.')

    def _can_start_navigation(self, targets, resuming=False):
        if self._requires_map_policy() and not self._policy_ready():
            return False, "Map policy is not approved"
        if self.hardened and not self._guard_ready():
            return False, "Motion gateway not armed"
        if self.hardened and self.telemetry["slam"].get("mode")=="saved-map localization" and (
                not self._localizer_ok or time.monotonic()-self._localizer_received>1.5):
            return False, "Saved-map registration unavailable"
        if self.get_parameter("require_health").value and (time.monotonic() - self._health_received > 2.0
                or not self.telemetry["hardware_health"].get("ready", False)):
            return False, "Required sensor and drive health unavailable"
        if self._requires_map_policy() and self.rtk_goal_verification and not self._gps_alignment()["available"]:
            return False, "Map-bound surveyed GPS alignment required"
        if getattr(self,'rtk_goal_verification',False) and not self._rtk_ready():
            return False, 'Fresh calibrated RTK-fixed position is required.'
        if not self.safety_manager.validate_auto_command():
            return False, 'Navigation requires AUTO mode and a cleared e-stop.'
        if self._active_navigation is not None and not resuming:
            return False, 'Navigation is already active or cancellation is pending.'
        if not self.check_nav2():
            return False, 'Nav2 NavigateToPose action unavailable.'
        if not self._update_pose_from_tf():
            return False, 'Fresh map-frame localization is required to navigate.'
        if self.geofence_manager.enabled and self._map_info is None:
            return False, 'The 2D map is required to publish the geofence keepout mask.'
        return self.geofence_manager.is_valid_mission(targets, self.telemetry['pose'], self.geofence_margin)

    @synchronized
    def send_nav_goal(self, x, y, yaw=None, z=None):
        target = self.mission_manager._coordinates(x, y, self.telemetry['pose']['z'] if z is None else z, yaw=None)
        success, message = self._can_start_navigation([target])
        if not success:
            return success, message
        operation = {'kind': 'nav', 'targets': [target], 'index': 0, 'cancelling': False}
        self._active_navigation = operation
        return self._dispatch_target(operation)

    @synchronized
    def send_waypoints(self, repeat=1):
        targets = copy.deepcopy(self.mission_manager.waypoints)
        success, message = self._can_start_navigation(targets)
        if not success:
            return success, message
        if not self.mission_manager.start_mission(repeat):
            return False, 'Write a nonempty mission before starting it.'
        operation = {'kind': 'mission', 'targets': targets, 'index': 0, 'cancelling': False}
        self._active_navigation = operation
        return self._dispatch_target(operation)

    @synchronized
    def pause_mission(self):
        operation = self._active_navigation
        if operation is None or operation['kind'] != 'mission' or operation.get('cancelling') or operation.get('paused'):
            return False, 'A running mission is required to pause.'
        if operation.get("capture_pending") or operation.get("arrival_pending"):
            return False, "Arrival/capture verification in progress; cancel if needed"
        return self._pause_operation(operation)

    def _pause_operation(self, operation):
        operation.update(pausing=True, cancelling=True, failure=False)
        if operation["kind"] == "mission":
            self.mission_manager.state = 'PAUSING'
        self.navigation.update(state='PAUSING', message='Waiting for Nav2 to stop.')
        handle = operation.get('handle')
        if handle is not None and not operation.get('cancel_sent'):
            operation['cancel_sent'] = True
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                self._trigger_estop(f'Mission pause cancellation failed: {exc}')
                return False, 'Pause failed; emergency stop asserted.'
        self.cmd_vel_pub.publish(Twist())
        return True, 'Mission pause requested.'

    @synchronized
    def resume_mission(self):
        operation = self._active_navigation
        if operation is None or operation["kind"] != "mission" or not operation.get('paused'):
            return False, 'Wait for a paused mission before resuming.'
        if operation.get("obstacle_hold") is not None:
            return False, "Automatic obstacle hold is active; cancel if intervention is needed"
        return self._resume_operation(operation)

    def _resume_operation(self, operation):
        valid, message = self._can_start_navigation(operation['targets'][operation['index']:], resuming=True)
        if not valid:
            return False, message
        operation.update(paused=False, pausing=False, cancelling=False)
        if operation["kind"] == "mission":
            self.mission_manager.state = 'RUNNING'
            self.mission_manager.message = f"Resuming waypoint {operation['index'] + 1}."
        return self._dispatch_target(operation)

    def _check_obstacle_hold(self):
        if not self.get_parameter("obstacle_hold_enabled").value or not self.get_parameter("use_sim_time").value:
            return
        operation = self._active_navigation
        if operation is None or self.safety_manager.estop_active:
            return
        now=time.monotonic()
        if operation.get("obstacle_hold") is None:
            if (self._obstacle_action != 1 or operation.get("paused") or operation.get("cancelling")
                    or operation.get("arrival_pending") or operation.get("capture_pending")):
                return
            if operation.get("hold_index") != operation["index"]:
                operation.update(hold_index=operation["index"], hold_attempts=0)
            operation["hold_attempts"] += 1
            if operation["hold_attempts"] > 3:
                self._trigger_estop("Obstacle hold retry limit exceeded.")
                return
            operation["obstacle_hold"] = now
            self._obstacle_clear_since = None
            self._pause_operation(operation)
            return
        timeout=float(self.get_parameter("obstacle_hold_timeout_s").value)
        dwell=float(self.get_parameter("obstacle_clear_dwell_s").value)
        if not (math.isfinite(timeout) and math.isfinite(dwell) and 1<=dwell<=timeout<=300):
            self._trigger_estop("Invalid obstacle hold policy.")
            return
        ready=False
        if operation.get("paused") and self._obstacle_action == 0:
            ready,_=self._can_start_navigation(operation["targets"][operation["index"]:], resuming=True)
            if self._requires_map_policy():
                ready = ready and self._api_lease_active and now-self._api_lease_time <= .5
        decision=hold_decision(now,operation["obstacle_hold"],self._obstacle_clear_since,
                               bool(operation.get("paused")),ready,timeout,dwell)
        if decision=="abort":
            self._trigger_estop("Obstacle hold timeout: defer or approve an alternative route.")
        elif decision=="resume":
            operation.pop("obstacle_hold",None)
            success,message=self._resume_operation(operation)
            if not success:
                self._trigger_estop("Obstacle resumption refused: "+message)

    def _dispatch_target(self, operation):
        target = dict(operation['targets'][operation['index']])
        if target['yaw'] is None:
            pose = self.telemetry['pose']
            dx, dy = target['x'] - pose['x'], target['y'] - pose['y']
            target['yaw'] = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else pose['yaw']
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.global_frame
        # Targets are fixed coordinates in the global frame. A zero stamp avoids
        # pinning long missions to a historical TF sample that leaves the cache.
        correction=operation.get('correction',(0.,0.))
        goal.pose.pose.position.x = target['x']+correction[0]
        goal.pose.pose.position.y = target['y']+correction[1]
        goal.pose.pose.position.z = target['z']
        goal.pose.pose.orientation.z = math.sin(target['yaw'] / 2.0)
        goal.pose.pose.orientation.w = math.cos(target['yaw'] / 2.0)
        self._next_request_id += 1
        request_id = self._next_request_id
        operation.update(request_id=request_id, target=target, handle=None, cancel_sent=False,arrival_pending=False)
        self.navigation.update(state='PENDING', message='Waiting for Nav2 goal acceptance.', target=target)
        try:
            future = self.nav_to_pose_client.send_goal_async(goal)
            future.add_done_callback(lambda completed: self._goal_response(completed, operation, request_id))
        except Exception as exc:
            self._finish_navigation(operation, 'FAILED', f'Could not send goal: {exc}')
            return False, str(exc)
        return True, 'Navigation goal sent.'

    @synchronized
    def _goal_response(self, future, operation, request_id):
        try:
            handle = future.result()
            if self._active_navigation is not operation or operation['request_id'] != request_id:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                state = 'FAILED' if not operation['cancelling'] or operation.get('failure') else 'CANCELLED'
                self._finish_navigation(operation, state, 'Nav2 rejected the goal.')
                return
            operation['handle'] = handle
            result_future = handle.get_result_async()
            result_future.add_done_callback(lambda completed: self._goal_result(completed, operation, request_id))
            if operation['cancelling']:
                # Stop requests can arrive while send_goal_async is awaiting acceptance.
                if not operation['cancel_sent']:
                    operation['cancel_sent'] = True
                    handle.cancel_goal_async()
            elif self._active_navigation is operation:
                self.navigation.update(state='RUNNING', message='Navigating to target.')
        except Exception as exc:
            if self._active_navigation is operation and operation['request_id'] == request_id:
                self._trigger_estop(f'Navigation action response failed: {exc}')
                self._finish_navigation(operation, 'FAILED', f'Navigation action response failed: {exc}')

    @synchronized
    def _goal_result(self, future, operation, request_id):
        if self._active_navigation is not operation or operation['request_id'] != request_id:
            return
        try:
            result = future.result()
            status = result.status
        except Exception as exc:
            self._trigger_estop(f'Navigation result unavailable: {exc}')
            self._finish_navigation(operation, 'FAILED', f'Navigation result unavailable: {exc}')
            return
        if operation.get('pausing'):
            operation.update(paused=True, pausing=False, cancelling=False, handle=None, cancel_sent=False)
            message = ("Obstacle hold; awaiting explicit clear state." if operation.get("obstacle_hold") is not None
                       else "Mission paused; resume continues the current waypoint.")
            if operation["kind"] == "mission":
                self.mission_manager.state = 'PAUSED'
                self.mission_manager.message = message
            self.navigation.update(state='PAUSED', message=message)
            return
        if operation['cancelling']:
            state = 'FAILED' if operation.get('failure') else 'CANCELLED'
            self._finish_navigation(operation, state, self.navigation['message'])
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            state = 'CANCELLED' if status == GoalStatus.STATUS_CANCELED else 'FAILED'
            self._finish_navigation(operation, state, f'Nav2 goal ended with status {status}.')
            return
        target = operation['target']
        if not self._update_pose_from_tf():
            self._trigger_estop('Nav2 reported success without fresh localization; arrival cannot be confirmed.')
            self._finish_navigation(operation, 'FAILED', 'Arrival cannot be confirmed: localization is stale.')
            return
        use_rtk=getattr(self,'rtk_goal_verification',False)
        if use_rtk and not self._rtk_ready():
            self._trigger_estop('RTK position unavailable at arrival.')
            self._finish_navigation(operation,'FAILED','RTK arrival could not be verified.')
            return
        pose=self.rtk_pose if use_rtk else self.telemetry['pose']
        tolerance=self.rtk_goal_tolerance if use_rtk else self.goal_verify_position_tolerance
        distance=math.dist([pose[a] for a in ('x','y','z')],[target[a] for a in ('x','y','z')])
        if distance>tolerance:
            if use_rtk and operation.get('corrections',0)<3:
                delta=[self.telemetry['pose'][a]-pose[a] for a in ('x','y')]
                corrected=dict(target,x=target['x']+delta[0],y=target['y']+delta[1])
                allowed,_=self.geofence_manager.is_valid_mission([corrected],self.telemetry['pose'],self.geofence_margin)
                if allowed and math.hypot(*delta)<=.5 and abs(target['z']-pose['z'])<=tolerance:
                    operation.update(correction=delta,corrections=operation.get('corrections',0)+1)
                    self.navigation.update(state='CORRECTING',message=f'RTK XYZ error {distance:.3f} m; bounded goal correction.')
                    self._dispatch_target(operation);return
            self._finish_navigation(operation,'FAILED',f'Arrival outside tolerance ({distance:.3f} m XYZ error); mission stopped.')
            return
        if getattr(self,'arrival_dwell_seconds',0)>0:
            operation.update(arrival_pending=True,arrival_started=None,arrival_stamps=set(),arrival_deadline=time.monotonic()+10.,handle=None)
            self.navigation.update(state='VERIFYING',message='Confirming stopped position with fresh measurements.')
            return
        self._complete_arrival(operation)

    def _check_arrival(self):
        operation=self._active_navigation
        if not operation or not operation.get('arrival_pending') or operation.get('cancelling'):return
        now=time.monotonic();target=operation['target']
        if now>operation['arrival_deadline']:
            self._finish_navigation(operation,'FAILED','Stopped arrival did not remain within tolerance.');return
        use_rtk=getattr(self,'rtk_goal_verification',False)
        if use_rtk and not self._rtk_ready():self._trigger_estop('RTK lost during arrival verification.');return
        pose=self.rtk_pose if use_rtk else self.telemetry['pose']
        tolerance=self.rtk_goal_tolerance if use_rtk else self.goal_verify_position_tolerance
        error=math.dist([pose[a] for a in ('x','y','z')],[target[a] for a in ('x','y','z')])
        # GLIM can report residual velocity when Gazebo and wheel odometry are stopped.
        # Require independent, fresh wheel motion before accepting an arrival.
        wheel = self._wheel_motion
        wheel_fresh = wheel is not None and now - self._wheel_received <= self._wheel_max_age
        linear_speed = math.hypot(wheel['linear_x'], wheel['linear_y']) if wheel_fresh else math.inf
        angular_speed = abs(wheel['angular_z']) if wheel_fresh else math.inf
        stopped = wheel_fresh and linear_speed <= .05 and angular_speed <= .05
        self.navigation.update(xyz_error_m=error,
                               verification_source='RTK' if use_rtk else 'SLAM TF',
                               stop_verification_source='wheel_odometry',
                               wheel_motion_fresh=wheel_fresh,
                               wheel_speed_mps=linear_speed if wheel_fresh else None)
        if not stopped or error>tolerance:
            operation['arrival_started']=None;operation['arrival_stamps'].clear();return
        if operation['arrival_started'] is None:operation['arrival_started']=now
        operation['arrival_stamps'].add(pose['stamp'] if use_rtk else self._last_tf_stamp)
        if now-operation['arrival_started']>=self.arrival_dwell_seconds and len(operation['arrival_stamps'])>=3:
            operation['arrival_pending']=False;self._complete_arrival(operation)

    def _check_capture(self):
        operation = self._active_navigation
        if not operation or not operation.get("capture_pending") or operation.get("cancelling"):
            return
        now = time.monotonic()
        if now > operation["capture_deadline"]:
            self._trigger_estop("Required camera capture timed out.")
            return
        if not self.pose_valid or self.safety_manager.estop_active:
            return
        meta = self.camera_metadata
        wheel = self._wheel_motion
        if (not self.latest_image or not meta.get("pose_valid") or not meta.get("pose")
                or meta.get("stamp", 0) <= operation["capture_after"]
                or now - self._image_received > 1.0
                or self._active_map_id() != operation["capture_map_id"]
                or wheel is None or now - self._wheel_received > self._wheel_max_age
                or math.hypot(wheel["linear_x"], wheel["linear_y"]) > .05
                or abs(wheel["angular_z"]) > .05):
            return
        error = math.dist([meta["pose"][key] for key in ("x","y","z")],
                          [operation["target"][key] for key in ("x","y","z")])
        if error > self.goal_verify_position_tolerance:
            return
        try:
            self.latest_capture = self.capture_store.save(self.latest_image, {
                **meta, "map_id": operation["capture_map_id"],
                "waypoint_id": operation["target"]["id"], "side": "front",
                "clock_type": "simulation" if self.get_parameter("use_sim_time").value else "ros_system"})
            self.capture_generation += 1
            operation["capture_pending"] = False
            operation["capture_completed_index"] = operation["index"]
            self.mission_manager.waypoints[operation["index"]]["capture_id"] = self.latest_capture["capture_id"]
            self._complete_arrival(operation)
        except (OSError, ValueError, TypeError):
            self._trigger_estop("Required capture could not be persisted.")

    def _complete_arrival(self,operation):
        if self._active_navigation is not operation or any(
                operation.get(k) for k in ('cancelling', 'paused', 'pausing', 'failure')):
            return
        if operation["kind"] == "mission" and operation["targets"][operation["index"]].get("capture"):
            if operation.get("capture_completed_index") != operation["index"]:
                map_id = self._active_map_id()
                if not map_id:
                    operation["capture_pending"] = True
                    self._trigger_estop("Cannot capture without a fresh map ID")
                    return
                operation.update(capture_pending=True, capture_map_id=map_id,
                                 capture_after=self.get_clock().now().nanoseconds / 1e9,
                                 capture_deadline=time.monotonic()+8.)
                self.navigation.update(state="VERIFYING", message="Awaiting fresh pose-qualified camera evidence")
                return
        operation.pop('correction',None);operation.pop('corrections',None)
        if operation['kind']=='mission':
            index=operation['index'];self.mission_manager.waypoints[index]['status']='COMPLETED'
            manager = self.mission_manager
            wrap = index + 1 == len(operation['targets'])
            if not wrap or manager.another_cycle():
                next_index = 0 if wrap else index + 1
                # Replan from the actual pose, including the last-to-first leg.
                ok, reason = self._can_start_navigation(operation['targets'][next_index:], resuming=True)
                if not ok:
                    self._trigger_estop('Patrol interrupted. ' + reason)
                    self._finish_navigation(operation, 'FAILED', reason)
                    return
                if wrap:
                    manager.next_cycle()
                operation.pop('capture_completed_index', None)
                operation['index'] = manager.current_waypoint_index = next_index
                manager.waypoints[next_index]['status'] = 'ACTIVE'
                manager.message = f'Cycle {manager.cycle}, navigating to waypoint {next_index+1}.'
                self._dispatch_target(operation)
                return
        self._finish_navigation(operation,'COMPLETED','Target reached; fresh XYZ position verified.')

    def _finish_navigation(self, operation, state, message):
        if self._active_navigation is not operation:
            return
        if operation['kind'] == 'mission':
            self.mission_manager.state = state
            self.mission_manager.message = message
            wp = self.mission_manager.waypoints[operation['index']]
            if state != 'COMPLETED' and wp['status'] != 'COMPLETED':
                wp['status'] = state
        if hasattr(self,'trial_status'):
            self.trial_status.publish(String(data=json.dumps({'state':state,'message':message,'wall_time':time.time(),'pose':self.telemetry['pose'],'target':operation.get('target')})))
        if hasattr(self,'map_save') and self.map_save.service_is_ready():
            self.map_save.call_async(Trigger.Request())
        self.navigation.update(state=state, message=message)
        self._active_navigation = None
        self.get_logger().info(message)

    @synchronized
    def get_telemetry_json(self):
        return json.dumps({'type': 'telemetry', 'timestamp': self.get_clock().now().nanoseconds / 1e9,
                           'operating_mode': self.operating_mode, 'odometry_mode': self.odometry_mode,
                           'autonomy_validated': self.autonomy_validated,
                           'health_fresh': time.monotonic()-self._health_received <= .5,
                           'pose': self.telemetry['pose'], 'pose_valid': self.pose_valid,
                           'battery': self._battery_status(), 'robot_info': self._robot_info(),
                           'gps_alignment': self._gps_alignment(),
                           'map_id': self._active_map_id(), 'map_policy_ready': self._policy_ready(),
                           'speed_zones': self.speed_zones, 'map_transition_blocked': self._map_transition_blocked,
                           'collision_action': self._obstacle_action,
                           'motion_guard': {**self._guard_status,'fresh':time.monotonic()-self._guard_received<=.5} if self.hardened else None,
                           'velocity': self.telemetry['velocity'], 'mode': self.safety_manager.mode,
                           'estop': self.safety_manager.estop_active, 'mission': self.mission_manager.get_status(),
                           'geofence': self.geofence_manager.get_status(), 'localization': self.telemetry['localization'],
                           'gnss': self.telemetry['gnss'], 'hardware_health': self.telemetry['hardware_health'], 'slam': self.telemetry.get('slam', {}),
                           'path_history': self.path_history, 'nav2_ready': self.nav2_ready, 'navigation': self.navigation})

    @synchronized
    def get_map_snapshot(self):
        return self.map_generation, json.dumps(self.map_data) if self.map_data else None

    @synchronized
    def get_pointcloud_json(self):
        return json.dumps({'type': 'pointcloud', 'data': self.pointcloud_data, **(self.pointcloud_metadata or {})})
