"""Contract adaptation, motion interlock, and independent GNSS monitoring."""
import json
from collections import deque
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, LaserScan, Imu, NavSatFix, Image
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from .timing_config import load_profile
from .timing import timed, CommandIntervals, fault
from .deployment_guard import FaultLatch, fresh, sample_valid, cap_increase, approach_margin
from tf2_ros import Buffer, TransformListener, TransformException
from niihan_description.point_cloud_utils import xyz_array
from . import commissioning as pi
from .contracts import DriveState, project_scan, enu
from .spatial_policy import validate_zones, limits_at, validate_operating_area, inside_operating_area

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE)


def parameter(node, name, default):
    node.declare_parameter(name, default)
    return node.get_parameter(name).value


def spin(kind, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = kind()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


class SensorAdapter(Node):
    def __init__(self):
        super().__init__('sensor_adapter')
        cloud = parameter(self, 'cloud_topic', '/niihan/raw/lidar/points')
        self.low = parameter(self, 'min_height', 0.10)
        self.high = parameter(self, 'max_height', 1.8)
        self.level_height = parameter(self, 'gravity_aligned_height', False)
        self.sync_scan = parameter(self, 'sync_scan_tf', False)
        if self.sync_scan:
            if not self.level_height or not self.get_parameter('use_sim_time').value:
                raise ValueError('Scan TF experiment requires simulation and gravity leveling')
            self.pending = deque(maxlen=4)
            self.last_scan_ns = 0
            self.retry_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(.01, self.retry_cloud, clock=self.retry_clock)
        self.scan_frame = parameter(self, 'scan_frame', 'base_footprint')
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.cloud_pub = self.create_publisher(PointCloud2, '/niihan/sensors/lidar/points', qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(PointCloud2, cloud, self.cloud, qos_profile_sensor_data)
        # Gazebo already bridges the sole forward camera onto the dashboard topic.
        if parameter(self, 'relay_camera', True):
            self.camera_pub = self.create_publisher(Image, '/niihan/sensors/panoramic/front/image_raw', qos_profile_sensor_data)
            self.create_subscription(Image, parameter(self, 'camera_topic', '/niihan/raw/camera/image_raw'), self.camera_pub.publish, qos_profile_sensor_data)

    def cloud(self, msg):
        if self.sync_scan:
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
            if stamp.nanoseconds > self.last_scan_ns:
                self.pending.append((time.monotonic(), stamp, msg))
                self.retry_cloud()
            return
        self.project_cloud(msg)

    def retry_cloud(self):
        # Never block the TF listener. Use the newest transformable measurement.
        now = time.monotonic()
        while self.pending and now-self.pending[0][0] >= .2:
            self.pending.popleft()
            self.get_logger().warning("Expired cloud waiting for measurement TF", throttle_duration_sec=5.)
        for index in range(len(self.pending)-1, -1, -1):
            _, stamp, msg = self.pending[index]
            if stamp.nanoseconds <= self.last_scan_ns:
                continue
            if self.tf.can_transform("odom", "base_footprint", stamp):
                for _ in range(index+1):
                    self.pending.popleft()
                self.last_scan_ns = stamp.nanoseconds
                self.project_cloud(msg, stamp)
                break

    def project_cloud(self, msg, level_stamp=None):
        try:
            tf = self.tf.lookup_transform('base_footprint', msg.header.frame_id, rclpy.time.Time.from_msg(msg.header.stamp))
            p = xyz_array(msg)
            q = tf.transform.rotation
            norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
            if norm < 1e-9:
                return
            x,y,z,w = q.x/norm,q.y/norm,q.z/norm,q.w/norm
            rotation = np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                                 [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                                 [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
            t = tf.transform.translation
            transformed = p @ rotation.T + np.array([t.x,t.y,t.z])
            if self.level_height:
                level=self.tf.lookup_transform("odom", "base_footprint", level_stamp if level_stamp is not None else rclpy.time.Time()).transform.rotation
                from .contracts import level_points
                transformed=level_points(transformed, [level.x,level.y,level.z,level.w])
        except (TransformException, ValueError) as exc:
            self.get_logger().warning(
                f"Navigation scan rejected: {exc}",
                throttle_duration_sec=5.0)
            return
        self.cloud_pub.publish(msg)
        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = self.scan_frame
        scan.angle_min = -math.pi
        scan.angle_increment = 2*math.pi/360
        scan.angle_max = scan.angle_min+359*scan.angle_increment
        scan.scan_time = 0.1
        scan.range_min,scan.range_max = 0.3,25.0
        scan.ranges = project_scan(transformed, low=self.low, high=self.high)
        self.scan_pub.publish(scan)


class HealthSupervisor(Node):
    def __init__(self):
        super().__init__('health_supervisor')
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.last = {}
        self.stamps = {}
        self.hardened = parameter(self, 'hardened_mode', False)
        self.pi_profile = parameter(self, 'pi_profile', False)
        wheel_requested = parameter(self, 'require_wheel_feedback', False)
        self.require_wheel = self.hardened or wheel_requested
        self.require_safety_input = parameter(self, 'require_safety_input', False)
        self.safety_ok = False
        self.start = time.monotonic()
        self.timeout = parameter(self, 'sensor_timeout', 1.0)
        self.require_gnss = parameter(self, 'require_gnss', False)
        self.require_cliff = parameter(self, 'require_cliff', False)
        self.quality = 'unknown'
        self.cliff = 'UNKNOWN'
        self.drive_ok = False
        self.gnss_ok = False
        self.gnss_accepted = False
        self.create_subscription(String,'/niihan/gnss/status',self.gnss_status,10)
        streams = [('/odom',Odometry),('/scan',LaserScan),('/niihan/imu/data',Imu),('/niihan/sensors/lidar/points',PointCloud2)]
        if self.require_wheel:
            streams.append(('/niihan/wheel/odom',Odometry))
        if self.require_safety_input:
            self.create_subscription(Bool,'/niihan/safety/drive_permitted',self.safety_input,10)
        for topic, kind in streams:
            self.create_subscription(kind,topic,lambda msg,t=topic:self.seen(t,msg),qos_profile_sensor_data)
        self.create_subscription(NavSatFix,'/niihan/gnss/fix',self.gnss,qos_profile_sensor_data)
        self.create_subscription(String,'/niihan/gnss/quality',self.gnss_quality,10)
        self.create_subscription(String,'/cliff/status',self.cliff_status,10)
        self.create_subscription(Bool,'/niihan/drive/healthy',self.drive_health,10)
        self.allowed = self.create_publisher(Bool,'/niihan/motion_permitted',10)
        self.status = self.create_publisher(String,'/niihan/health',10)
        self.create_timer(0.1,self.check,clock=self.steady)

    def seen(self, topic, msg):
        if self.pi_profile and not pi.frame_ok(topic, msg):
            self.last.pop(topic, None)
            return
        if isinstance(msg,LaserScan) and not any(math.isfinite(v) and msg.range_min<=v<=msg.range_max for v in msg.ranges):return
        if isinstance(msg,PointCloud2) and (not msg.width or not {'x','y','z'}.issubset({f.name for f in msg.fields})):return
        if isinstance(msg,Imu) and not all(math.isfinite(v) for v in (msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z)):return
        if isinstance(msg,Odometry) and not all(math.isfinite(v) for v in (msg.pose.pose.position.x,msg.pose.pose.position.y,msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.angular.z)):return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        age = self.get_clock().now().nanoseconds/1e9-stamp
        if stamp > 0 and -0.05 <= age <= self.timeout:
            if self.hardened and not sample_valid(stamp,self.stamps.get(topic,-math.inf),stamp+age,self.timeout):
                return
            self.stamps[topic]=stamp
            self.last[topic] = time.monotonic()

    def gnss(self,msg):
        self.seen('/niihan/gnss/fix',msg)
        self.gnss_ok = msg.status.status >= 0 and all(math.isfinite(v) for v in (msg.latitude,msg.longitude,msg.altitude))

    def gnss_status(self,msg):
        try:self.gnss_accepted=json.loads(msg.data).get('accepted') is True
        except (ValueError,AttributeError):self.gnss_accepted=False
        self.last['gnss_status']=time.monotonic()

    def gnss_quality(self,msg):
        self.quality=msg.data
        self.last['quality']=time.monotonic()

    def cliff_status(self,msg):
        self.cliff=msg.data
        self.last['cliff']=time.monotonic()
        if self.pi_profile and self.cliff != 'SAFE':
            self.allowed.publish(Bool(data=False))

    def safety_input(self,msg):
        self.safety_ok=bool(msg.data)
        self.last['safety_input']=time.monotonic()
        if self.pi_profile and not self.safety_ok:
            self.allowed.publish(Bool(data=False))

    def drive_health(self,msg):
        self.drive_ok=msg.data
        self.last['drive']=time.monotonic()
        if self.pi_profile and not self.drive_ok:
            self.allowed.publish(Bool(data=False))

    def check(self):
        now=time.monotonic()
        required=['/odom','/scan','/niihan/imu/data','/niihan/sensors/lidar/points','drive']
        if self.require_wheel: required.append('/niihan/wheel/odom')
        faults=[t for t in required if now-self.last.get(t,-math.inf)>self.timeout]
        if self.require_safety_input and (not self.safety_ok or not fresh(now,self.last.get('safety_input',-math.inf),.3)):
            faults.append('independent_safety_input_unavailable')
        if not self.drive_ok:faults.append('drive_fault')
        if self.require_gnss and (not self.gnss_ok or not self.gnss_accepted or now-self.last.get('gnss_status',-math.inf)>self.timeout or self.quality!='rtk_fixed' or
                                 now-self.last.get('/niihan/gnss/fix',-math.inf)>self.timeout or
                                 now-self.last.get('quality',-math.inf)>self.timeout):
            faults.append('gnss_not_fixed_or_stale')
        if self.require_cliff and (self.cliff != 'SAFE' or now-self.last.get('cliff',-math.inf)>self.timeout):
            faults.append('cliff_unavailable')
        permission=Bool();permission.data=not faults;self.allowed.publish(permission)
        indicators = {t: t not in faults for t in required}
        indicators.update(drive=self.drive_ok and 'drive' not in faults,
                          safety='independent_safety_input_unavailable' not in faults,
                          cliff='cliff_unavailable' not in faults)
        status=String();status.data=json.dumps({'ready':not faults,'faults':faults,'gnss_quality':self.quality,
                                               'require_gnss':self.require_gnss,'cliff':self.cliff,'checks':indicators})
        self.status.publish(status)


class MotionGateway(Node):
    def __init__(self):
        super().__init__('motion_gateway')
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.state=DriveState(enabled=parameter(self,'drive_enabled',False))
        self.hardened=parameter(self,'hardened_mode',False)
        sim = self.get_parameter('use_sim_time').value
        profile = load_profile(parameter(self, 'timing_config_dir', ''), sim)
        self.physical = parameter(self, 'commissioning', False)
        if self.physical != (profile.get('operating_mode') == pi.PHYSICAL):
            raise ValueError('Gateway mode conflicts with the launch profile')
        if sim and self.resolve_topic_name('/niihan/drive/cmd_vel') == '/niihan/drive/cmd_vel':
            raise ValueError('Simulation requires an isolated command topic')
        if self.state.enabled and not sim:
            raise ValueError('Hardware can never start armed')
        if self.physical:
            if (not self.hardened or sim or self.resolve_topic_name('/niihan/cmd_vel') != '/niihan/cmd_vel/safe'
                    or self.resolve_topic_name('/niihan/drive/cmd_vel') != '/niihan/drive/cmd_vel'):
                raise ValueError('Commissioning requires the hardened collision-monitored Pi path')
            self.authorization = pi.Authorization(pi.launch_key())
            self.graph_at = self.safety_at = -math.inf
            self.graph_faults = ['Waiting for ROS discovery']
            self.safety_ok = False
            self.create_subscription(Bool, '/niihan/safety/drive_permitted', self.safety_input, 1)
            self.create_subscription(String, pi.CHANNEL, self.authorize, 1)
        self.limits = profile['limits']
        self.state.timeout = self.limits['command']
        self.guard=FaultLatch()
        self.timing_diagnostics = parameter(self, 'timing_diagnostics', False)
        self.intervals = CommandIntervals() if self.timing_diagnostics else None
        self.blocker = None
        self.pending_fault = None
        self.estop_seen=False
        if self.hardened: self.state.estop=True
        self.permission_time=-math.inf
        self.max_linear=parameter(self,'max_linear_speed',0.3)
        self.max_angular=parameter(self,'max_angular_speed',0.6)
        if not all(math.isfinite(v) and v > 0 for v in (self.max_linear,self.max_angular)):
            raise ValueError("Invalid commissioned speed caps")
        if self.physical and (self.max_linear > .30 or self.max_angular > .60):
            raise ValueError('Hardware speed cap exceeded')
        self.require_lease = parameter(self, "require_control_lease", False)
        self.require_spatial = parameter(self, "require_spatial_policy", False)
        self.zone_margin = parameter(self, "speed_zone_margin_m", .5)
        if not math.isfinite(self.zone_margin) or self.zone_margin < 0:
            raise ValueError("Invalid spatial policy margin")
        self.lease_time = -math.inf
        self.lease_ok = False
        self.policy_time = -math.inf
        self.policy = None
        self.policy_raw = None
        self.map_id = None
        self.map_time = -math.inf
        if self.require_lease:
            self.create_subscription(Bool, "/niihan/api/control_permitted", self.lease, 10)
        if self.require_spatial:
            self.policy_tf = Buffer(node=self)
            self.policy_listener = TransformListener(self.policy_tf,self)
            self.create_subscription(String, "/niihan/api/speed_policy", self.speed_policy, 10)
            self.create_subscription(String, "/niihan/slam/status", self.slam_identity, 10)
        if self.hardened:
            if not self.require_lease or not self.require_spatial:
                raise ValueError("Hardened gateway requires lease and spatial policy")
            self.intent=False
            self.intent_time=-math.inf
            self.wheel_time=-math.inf
            self.wheel_stamp=-math.inf
            self.wheel_stationary=False
            self.last_output=(0.,0.)
            self.last_tick=time.monotonic()
            self.area=None
            self.intent_since=-math.inf
            self.last_guard_report=-math.inf
            self.zone_margin=max(self.zone_margin,approach_margin(
                (max(.45, parameter(self,'footprint_radius',.45)) if self.physical
                 else parameter(self,'simulation_footprint_radius',.45)),
                parameter(self,'simulation_pose_uncertainty',.05),self.max_linear,
                parameter(self,'simulation_reaction_time',.5),
                parameter(self,'simulation_braking_deceleration',.5)))
            self.linear_accel=parameter(self,'simulation_linear_accel',.3)
            self.angular_accel=parameter(self,'simulation_angular_accel',.6)
            if not all(math.isfinite(v) and v>0 for v in (self.linear_accel,self.angular_accel)):
                raise ValueError("Invalid acceleration envelope")
            self.create_subscription(Bool,"/niihan/api/motion_intent",self.motion_intent,10)
            self.create_subscription(Odometry,"/niihan/wheel/odom",self.wheel,qos_profile_sensor_data)
            self.guard_pub=self.create_publisher(String,"~/guard_status",10)
            if not self.physical:
                self.create_service(Trigger,"~/reset_fault",self.reset_fault)
        self.pub=self.create_publisher(Twist,'/niihan/drive/cmd_vel',1 if self.physical else 10)
        self.create_subscription(Twist,'/niihan/cmd_vel',self.command,1 if self.physical else 10)
        self.create_subscription(Bool,'/niihan/motion_permitted',self.permission,10)
        self.create_subscription(Bool,'/niihan/e_stop',self.estop,LATCHED)
        self.create_timer(0.02,self.tick,clock=self.steady)

    def safety_input(self, msg):
        self.safety_at = time.monotonic()
        self.safety_ok = msg.data
        if not msg.data:
            self.trip('independent_permission_lost', fault('safety_permission', 0., .3))
            self.tick()

    def physical_checks(self, now, force=False):
        if force or not fresh(now, self.graph_at, .1):
            self.graph_faults = pi.graph_errors(self)
            self.graph_at = now
        return {
            'graph': not self.graph_faults,
            'safety_permission': self.safety_ok and fresh(now, self.safety_at, .3),
            'wheel_feedback': fresh(now, self.wheel_time, self.limits['wheel']),
            'stop_clear': self.estop_seen and not self.state.estop,
            'health': self.state.permitted and fresh(now, self.permission_time, self.limits['health']),
            'control': self.lease_ok and fresh(now, self.lease_time, self.limits['lease']),
            'intent_heartbeat': fresh(now, self.intent_time, self.limits['intent']),
            'map_policy': bool(self.policy and self.map_id == self.policy[0]
                               and fresh(now, self.policy_time, self.limits['policy'])
                               and fresh(now, self.map_time, self.limits['map'])),
            'armed_map': not self.state.enabled or self.authorization.bound_map == self.map_id,
        }

    def revoke(self):
        if self.state.enabled:
            self.authorization.invalidate()
        self.state.enabled = False
        self.state.received = -math.inf
        self.last_output = (0., 0.)

    def authorize(self, msg):
        now = time.monotonic()
        request = self.authorization.verify(msg.data, now, self.map_id)
        if request is None:
            return
        action, ticket = request
        ok = False
        if (not self.state.enabled and self.wheel_stationary and not self.intent
              and all(self.physical_checks(now, force=True).values()) and self.prerequisites(now)):
            if action == 'reset_hardware_guard' and self.guard.latched:
                ok = self.guard.reset(now, True, self.wheel_stationary, not self.intent)
            elif action == 'arm_hardware' and not self.guard.latched:
                self.authorization.bound_map = self.map_id
                self.guard.epoch = now
                self.state.enabled = True
                ok = True
            self.state.received = -math.inf
            self.last_output = (0., 0.)
        self.authorization.last = {'ticket': ticket, 'ok': ok}
        self.last_guard_report = -math.inf
        self.tick()

    def trip(self, reason, detail):
        if self.timing_diagnostics and not self.guard.latched:
            detail = dict(detail, reason=reason, unix_ns=time.time_ns(), steady_s=time.monotonic())
            self.pending_fault = detail
            self.guard.trip(reason, detail)
        else:
            self.guard.trip(reason)

    @timed
    def command(self,msg):
        now = time.monotonic()
        if getattr(self, 'physical', False) and (not self.state.enabled or not self.intent):
            self.state.received = -math.inf
            return
        self.state.receive(msg.linear.x,msg.angular.z,now)
        if getattr(self, 'physical', False) and not math.isfinite(self.state.received):
            self.trip('invalid_command', fault('protected_command', None, self.state.timeout))
        if self.intervals:
            self.intervals.add(now, self.get_logger())

    @timed
    def permission(self,msg):
        self.permission_time=time.monotonic()
        self.state.permitted=msg.data
        if self.hardened and not msg.data:
            self.trip('health_permission_lost', fault('health_denied', 0., self.limits["health"]))
            self.state.received=-math.inf

    @timed
    def estop(self,msg):
        self.estop_seen=True
        self.state.estop=msg.data
        if self.hardened and msg.data: self.trip('software_stop', fault('e_stop', 0., None))
        self.state.received=-math.inf
        self.tick()

    @timed
    def lease(self,msg):
        self.lease_time=time.monotonic()
        if self.lease_ok != bool(msg.data):
            self.state.received=-math.inf
        self.lease_ok=bool(msg.data)
        if self.hardened and not self.lease_ok: self.trip('control_permission_lost', fault('control_denied', 0., self.limits["lease"]))

    @timed
    def slam_identity(self,msg):
        try:
            identity=json.loads(msg.data).get("map_id")
            self.map_id=identity if isinstance(identity,str) and identity else None
        except (ValueError,TypeError,AttributeError):
            self.map_id=None
        self.map_time=time.monotonic()

    @timed
    def speed_policy(self,msg):
        if self.policy is not None and msg.data == self.policy_raw:
            self.policy_time=time.monotonic()
            return
        try:
            policy=json.loads(msg.data)
            identity=policy["map_id"]
            if not isinstance(identity,str) or not identity:
                raise ValueError("Map identity unavailable")
            zones=validate_zones(policy['zones'])
            if self.hardened:
                self.area=validate_operating_area(policy['boundary'],policy['no_go_zones'])
            self.policy=(identity,zones)
            self.policy_raw=msg.data
            self.policy_time=time.monotonic()
        except (ValueError,TypeError,KeyError,AttributeError,OverflowError):
            self.policy=None

    def spatial_limits(self,now):
        if not self.require_spatial:
            return self.max_linear,self.max_angular
        if (self.policy is None or now-self.policy_time>self.limits["policy"] or now-self.map_time>self.limits["map"]
                or self.map_id!=self.policy[0]):
            return 0.,0.
        try:
            tf=self.policy_tf.lookup_transform("map","base_footprint",rclpy.time.Time())
            stamp=tf.header.stamp.sec+tf.header.stamp.nanosec/1e9
            age=self.get_clock().now().nanoseconds/1e9-stamp
            if stamp<=0 or not -.1<=age<=self.limits["tf"]:
                return 0.,0.
            p=tf.transform.translation
            return limits_at(self.policy[1],p.x,p.y,self.zone_margin,self.max_linear,self.max_angular)
        except (TransformException,ValueError):
            return 0.,0.

    @timed
    def motion_intent(self,msg):
        if bool(msg.data)!=self.intent:
            self.state.received=-math.inf
            self.intent_since=time.monotonic()
        self.intent=bool(msg.data)
        self.intent_time=time.monotonic()

    @timed
    def wheel(self,msg):
        now=time.monotonic()
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if getattr(self, 'physical', False) and not pi.frame_ok('/niihan/wheel/odom', msg):
            self.wheel_time = -math.inf
            self.wheel_stationary = False
            return
        v=msg.twist.twist
        values=(v.linear.x,v.linear.y,v.angular.z)
        if not all(math.isfinite(x) for x in values):
            self.wheel_time=-math.inf
            return
        if not sample_valid(stamp,self.wheel_stamp,self.get_clock().now().nanoseconds/1e9,self.limits["wheel"]):
            return
        self.wheel_stamp=stamp
        self.wheel_time=now
        self.wheel_stationary=math.hypot(*values[:2])<=.02 and abs(values[2])<=.02

    def prerequisites(self,now):
        self.blocker = None

        def reject(name, received=None, limit=None):
            if self.timing_diagnostics or getattr(self, 'physical', False) is True:
                self.blocker = fault(name, None if received is None else now-received, limit)
            return False

        if not self.estop_seen or self.state.estop:
            return reject("e_stop" if self.estop_seen else "e_stop_unseen")
        if not fresh(now, self.permission_time, self.limits["health"]):
            return reject("health", self.permission_time, self.limits["health"])
        if not self.state.permitted:
            return reject("health_denied", self.permission_time, self.limits["health"])
        if not self.lease_ok or not fresh(now, self.lease_time, self.limits["lease"]):
            return reject("control_lease", self.lease_time, self.limits["lease"])
        if not fresh(now, self.intent_time, self.limits["intent"]):
            return reject("intent_heartbeat", self.intent_time, self.limits["intent"])
        if not fresh(now, self.wheel_time, self.limits["wheel"]):
            return reject("wheel_odom", self.wheel_time, self.limits["wheel"])
        if self.policy is None or not fresh(now, self.policy_time, self.limits["policy"]):
            return reject("spatial_policy", self.policy_time, self.limits["policy"])
        if not fresh(now, self.map_time, self.limits["map"]):
            return reject("map_identity", self.map_time, self.limits["map"])
        if self.map_id != self.policy[0]:
            return reject("map_mismatch", self.map_time, self.limits["map"])
        pose = self.policy_pose(now)
        if pose is None:
            return False
        if self.area is None or not inside_operating_area(self.area, *pose, self.zone_margin):
            return reject("operating_area")
        return True

    @timed
    def reset_fault(self,request,response):
        now=time.monotonic()
        ok=self.guard.reset(now,self.prerequisites(now),
                            self.wheel_stationary and fresh(now,self.wheel_time,self.limits["wheel"]),
                            not self.intent)
        if ok:
            self.state.received=-math.inf
            self.last_output=(0.,0.)
        response.success=ok
        response.message=("Fault reset; new motion request required" if ok else
                          "Reset denied: require fresh health, lease, policy, clear stop, stationary wheels and idle intent")
        return response

    def policy_pose(self,now):
        try:
            tf=self.policy_tf.lookup_transform("map","base_footprint",rclpy.time.Time())
            stamp=tf.header.stamp.sec+tf.header.stamp.nanosec/1e9
            age=self.get_clock().now().nanoseconds/1e9-stamp
            p=tf.transform.translation
            if stamp>0 and -.1<=age<=self.limits["tf"] and all(math.isfinite(v) for v in (p.x,p.y)):
                return p.x,p.y
            if self.timing_diagnostics or getattr(self, 'physical', False) is True:
                self.blocker = fault("tf_invalid", age, -.1 if age < -.1 else self.limits["tf"], "ros")
        except (TransformException,ValueError):
            if self.timing_diagnostics or getattr(self, 'physical', False) is True:
                self.blocker = fault("tf_missing", None, self.limits["tf"], "ros")
        return None

    @timed
    def tick(self):
        now=time.monotonic()
        original_received = self.state.received
        if now-self.permission_time>self.limits["health"]:self.state.permitted=False
        if self.require_lease and (not self.lease_ok or now-self.lease_time>self.limits["lease"]):
            self.state.received=-math.inf
        linear,angular=self.state.output(now)
        max_linear,max_angular=self.spatial_limits(now)
        if self.require_spatial and max_linear==0 and max_angular==0:
            self.state.received=-math.inf
        linear=max(-max_linear,min(max_linear,linear))
        angular=max(-max_angular,min(max_angular,angular))
        if self.hardened:
            physical = getattr(self, 'physical', False) is True
            prerequisites=self.prerequisites(now)
            if physical:
                checks = self.physical_checks(now)
                checks['spatial_and_interlocks'] = prerequisites
                prerequisites = all(checks.values())
                if not prerequisites and not self.guard.latched:
                    name = next(k for k, value in checks.items() if not value)
                    self.trip(name, self.blocker or fault(name, None, None))
                if self.intent and not self.state.enabled:
                    self.trip('intent_while_disarmed', fault('intent', None, None))
                if self.intent and now-self.intent_since>self.state.timeout and not fresh(
                        now, self.state.received, self.state.timeout):
                    self.trip('protected_command_timeout', fault('protected_command', None, self.state.timeout))
            if self.intent and now-self.intent_since>.5 and not fresh(now,self.state.received,self.state.timeout):
                if self.timing_diagnostics is True and not self.guard.latched:
                    self.trip("protected_command_timeout", self.blocker or
                              fault("protected_command", now-original_received, self.state.timeout))
                self.guard.trip("protected_command_timeout")
            if self.timing_diagnostics is True and not prerequisites and not self.guard.latched:
                self.trip("interlock_unavailable", self.blocker)
            allowed=self.guard.permits(now,self.state.received,prerequisites,self.intent)
            if physical and self.guard.latched:
                self.revoke()
            if not allowed:
                linear=angular=0.
                self.state.received=-math.inf
            dt=max(0.,now-self.last_tick)
            linear=cap_increase(self.last_output[0],linear,self.linear_accel,dt)
            angular=cap_increase(self.last_output[1],angular,self.angular_accel,dt)
            self.last_output=(linear,angular)
            self.last_tick=now
        # Publish the protected output (including a stop) before serializing status.
        msg=Twist()
        msg.linear.x=linear
        msg.angular.z=angular
        self.pub.publish(msg)
        if self.hardened:
            if now-self.last_guard_report>=.1:
                extra = {}
                if self.timing_diagnostics:
                    extra = dict(first_fault=self.guard.first_fault, failed=self.blocker)
                if physical:
                    extra.update(failed=self.blocker, operating_mode=pi.PHYSICAL, checks=checks, graph_errors=self.graph_faults,
                                 stationary=self.wheel_stationary and checks['wheel_feedback'],
                                 challenge=self.authorization.challenge, result=self.authorization.last,
                                 state=pi.operating_state(self.state.enabled, self.state.estop,
                                    self.guard.latched, self.guard.reason, prerequisites,
                                    self.wheel_stationary, not self.intent))
                self.guard_pub.publish(String(data=json.dumps({**extra,"latched":self.guard.latched,
                    "reason":self.guard.reason,"intent":self.intent,"enabled":self.state.enabled,
                    "prerequisites":prerequisites,"command":[linear,angular]})))
                self.last_guard_report=now
        if self.timing_diagnostics is True and self.pending_fault:
            self.get_logger().warning("first_fault " + json.dumps(self.pending_fault))
            self.pending_fault = None


class GnssMonitor(Node):
    def __init__(self):
        super().__init__('gnss_monitor')
        self.datum=tuple(parameter(self,n,v) for n,v in [('datum_latitude',12.9716),('datum_longitude',77.5946),('datum_altitude',0.0)])
        self.maximum=parameter(self,'maximum_horizontal_variance',25.0)
        self.pub=self.create_publisher(Odometry,'/niihan/gnss/odometry',10)
        self.status=self.create_publisher(String,'/niihan/gnss/status',10)
        self.create_subscription(NavSatFix,'/niihan/gnss/fix',self.fix,qos_profile_sensor_data)

    def fix(self,msg):
        accepted=msg.status.status>=0 and msg.position_covariance_type!=0
        cov=np.array(msg.position_covariance).reshape(3,3)
        accepted=accepted and np.isfinite(cov).all() and np.linalg.eigvalsh((cov+cov.T)/2).min()>=0 and 0<max(cov[0,0],cov[1,1])<=self.maximum
        age=self.get_clock().now().nanoseconds/1e9-(msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
        accepted=accepted and -0.05<=age<=1.0
        try:xyz=enu(msg.latitude,msg.longitude,msg.altitude,self.datum)
        except ValueError:accepted=False;xyz=np.zeros(3)
        status=String();status.data=json.dumps({'accepted':bool(accepted),'latitude':msg.latitude if math.isfinite(msg.latitude) else None,
                                              'longitude':msg.longitude if math.isfinite(msg.longitude) else None,'frame':'gnss_local'})
        self.status.publish(status)
        if not accepted:return
        odom=Odometry();odom.header=msg.header;odom.header.frame_id='gnss_local';odom.child_frame_id='gnss_link'
        odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z=map(float,xyz)
        odom.pose.pose.orientation.w=1.0
        for row in range(3):
            for col in range(3):odom.pose.covariance[row*6+col]=float(cov[row,col])
        odom.pose.covariance[21]=odom.pose.covariance[28]=odom.pose.covariance[35]=1e6
        self.pub.publish(odom)


def sensor_adapter_main(args=None):spin(SensorAdapter,args)
def health_main(args=None):spin(HealthSupervisor,args)
def motion_main(args=None):spin(MotionGateway,args)
def gnss_monitor_main(args=None):spin(GnssMonitor,args)
