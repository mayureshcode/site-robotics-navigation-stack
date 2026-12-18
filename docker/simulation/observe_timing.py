"""Read-only Testyard timing observer. Pipe to python3 -u - inside the container."""
import json
import time


class Monitor:
    def __init__(self):
        self.last = {}
        self.flags = {}
        self.active = False
        self.since = 0.
        self.warned = False
        self.next_report = 0.

    def update(self, name, now, value=None):
        if name == "safe" and self.active:
            gap = now - max(self.since, self.last.get(name, self.since))
            if gap >= .20:
                print(f"safe delivery gap {gap:.3f}s")
            self.warned = False
        self.last[name] = now
        if value is not None and self.flags.get(name) != value:
            self.flags[name] = value
            print(f"{now:.3f} {name}={value}")
            if name == "intent":
                self.active = value
                self.since = now
                self.warned = False

    def report(self, now):
        if self.active and not self.warned and now-max(self.since, self.last.get("safe", self.since)) > .25:
            print("No safe command observed for 250 ms during intent")
            self.warned = True
        if now >= self.next_report:
            print("seconds since receipt:", " ".join(
                f"{k}={now-v:.3f}" for k, v in sorted(self.last.items())))
            self.next_report = now + 2.


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool, String
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node("testyard_timing_observer")
    monitor = Monitor()

    def callback(msg, name):
        value = None
        if isinstance(msg, Bool):
            value = msg.data
        elif name == "guard":
            data = json.loads(msg.data)
            value = {k: data.get(k) for k in ("latched", "reason", "prerequisites", "intent")}
        monitor.update(name, time.monotonic(), value)

    for name, kind, topic in [
        ("guard", String, "/simulation_motion_gateway/guard_status"),
        ("health", Bool, "/niihan/motion_permitted"),
        ("control", Bool, "/niihan/api/control_permitted"),
        ("intent", Bool, "/niihan/api/motion_intent"),
        ("estop", Bool, "/niihan/e_stop"),
        ("safe", Twist, "/niihan/cmd_vel/safe"),
        ("wheel", Odometry, "/niihan/wheel/odom"),
        ("scan", LaserScan, "/niihan/navigation/scan"),
        ("policy", String, "/niihan/api/speed_policy"),
        ("map_status", String, "/niihan/slam/status"),
    ]:
        node.create_subscription(kind, topic, lambda msg, key=name: callback(msg, key),
                                 qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 120
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            monitor.report(time.monotonic())
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
