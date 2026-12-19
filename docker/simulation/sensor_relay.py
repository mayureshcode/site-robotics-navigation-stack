#!/usr/bin/env python3
"""Simulation-only topic adapter. Preserve timestamps and reject unknown frames."""
import sys
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu, Image, CameraInfo
from nav_msgs.msg import Odometry

class Relay(Node):
    def __init__(self, prefix):
        super().__init__("container_sim_sensor_relay", parameter_overrides=[
            Parameter("use_sim_time", value=True)])
        p = "/" + prefix
        self.forward(PointCloud2, p + "/sensors/unitree_lidar/points",
                     "/niihan/raw/lidar/points", ("unitree_l2_link", "unitree_l2_sensor"), "unitree_l2_link")
        if prefix == "warehouse":
            self.forward(Imu, p + "/imu/data", "/niihan/imu/data", ("imu_link", "imu_sensor"), "imu_link")
            self.forward(Odometry, p + "/wheel/odom", "/niihan/wheel/odom")
            for kind, tail in [(Image, "image_raw"), (CameraInfo, "camera_info")]:
                self.forward(kind, p + "/sensors/panoramic/front/" + tail,
                             "/niihan/sensors/panoramic/front/" + tail)
    def forward(self, cls, src, dst, frames=(), target=None):
        pub = self.create_publisher(cls, dst, qos_profile_sensor_data)
        def callback(msg):
            if frames:
                if msg.header.frame_id.split("/")[-1] not in frames:
                    self.get_logger().warning("Unexpected frame on " + src, throttle_duration_sec=5)
                    return
                msg.header.frame_id = target
            pub.publish(msg)
        self.create_subscription(cls, src, callback, qos_profile_sensor_data)

def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("niihan", "warehouse"):
        raise SystemExit("Expected simulator topic prefix")
    rclpy.init()
    node = Relay(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()
