#!/usr/bin/env python3
"""Isolated Gazebo regression-test adapter. Never use with physical actuators."""
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock as ClockMsg
from std_msgs.msg import Bool

CMD_IN = '/niihan/simulation/drive/cmd_vel'
CMD_OUT = '/niihan/gazebo_cmd_vel'
WHEEL = '/niihan/wheel/odom'
HEALTH = '/niihan/drive/healthy'

class SimDrive(Node):
    def __init__(self):
        super().__init__('seaport_sim_drive_adapter')
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.clock_stamp = None
        self.clock_advance = -math.inf
        self.wheel_stamp = None
        self.wheel_received = -math.inf
        self.command_received = -math.inf
        self.command = Twist()
        self.ready = False
        self.pub = self.create_publisher(Twist, CMD_OUT, 1)
        self.health = self.create_publisher(Bool, HEALTH, 1)
        self.create_subscription(ClockMsg, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, WHEEL, self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Twist, CMD_IN, self.on_command, 1)
        self.create_timer(0.05, self.tick, clock=self.steady)
        self.get_logger().info('SIMULATION ONLY: waiting for live Gazebo clock, wheel odometry, and bridge.')

    @staticmethod
    def stamp(s):
        return s.sec + s.nanosec / 1e9

    def on_clock(self, msg):
        t = self.stamp(msg.clock)
        if self.clock_stamp is None or t > self.clock_stamp:
            self.clock_advance = time.monotonic()
        elif t < self.clock_stamp:
            self.clock_advance = -math.inf
            self.wheel_stamp = None
            self.wheel_received = self.command_received = -math.inf
            self.ready = False
        self.clock_stamp = t

    def on_wheel(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        t = self.stamp(msg.header.stamp)
        if not all(math.isfinite(x) for x in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.x,v.y,v.z,w.x,w.y,w.z)) or t <= 0:
            self.wheel_received = -math.inf
            return
        if self.wheel_stamp is None or t > self.wheel_stamp:
            self.wheel_stamp = t
            self.wheel_received = time.monotonic()

    def on_command(self, msg):
        vals = (msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)
        if not self.ready or not all(math.isfinite(x) for x in vals) or any(abs(x)>1e-6 for x in vals[1:5]):
            self.command_received = -math.inf
            return
        cmd = Twist()
        # Temporary commissioning limits for the first stationary/low-speed tests.
        cmd.linear.x = max(-0.10, min(0.10, msg.linear.x))
        cmd.angular.z = max(-0.30, min(0.30, msg.angular.z))
        self.command = cmd
        self.command_received = time.monotonic()

    def tick(self):
        now = time.monotonic()
        bridge = self.get_subscriptions_info_by_topic(CMD_OUT)
        wheel = self.get_publishers_info_by_topic(WHEEL)
        gateway = self.get_publishers_info_by_topic(CMD_IN)
        bridge_ok = bool(bridge) and all(x.node_name == 'ros_gz_bridge' for x in bridge)
        wheel_ok = len(wheel) == 1 and wheel[0].node_name == 'ros_gz_bridge'
        gateway_ok = len(gateway) == 1 and gateway[0].node_name == 'simulation_motion_gateway'
        clock_ok = self.clock_stamp is not None and now-self.clock_advance < 0.5
        fresh_wheel = (self.wheel_stamp is not None and self.clock_stamp is not None
                       and now-self.wheel_received < 0.5
                       and -0.10 <= self.clock_stamp-self.wheel_stamp <= 0.5)
        ok = bool(bridge_ok and wheel_ok and gateway_ok and clock_ok and fresh_wheel)
        if ok != self.ready:
            self.command_received = -math.inf
            self.get_logger().info(f'sim drive ready={ok} bridge={bridge_ok} wheel_source={wheel_ok} gateway={gateway_ok} clock={clock_ok} wheel_fresh={fresh_wheel}')
        self.ready = ok
        self.health.publish(Bool(data=ok))
        self.pub.publish(self.command if ok and now-self.command_received <= 0.25 else Twist())

    def stop(self):
        self.ready = False
        self.health.publish(Bool(data=False))
        self.pub.publish(Twist())


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '190' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise SystemExit('Refusing to start outside isolated localhost simulation domain 190.')
    rclpy.init()
    node = SimDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
