"""Read-only Testyard benchmark. Run from repo root with Python 3.10+."""
import argparse
import asyncio
import json
import subprocess
import sys
import time
from pathlib import Path

ROUTE = [(1., 0.), (2., 0.), (3., 0.), (2., 0.), (1., 0.)]
DURATION = 600
COMMANDS = ("controller", "smoother", "selected", "safe")


def emit(event, **kwargs):
    print(json.dumps(dict(event=event, wall=time.time(), t=time.monotonic(), **kwargs)))


def matches(mission):
    w = mission.get("waypoints", [])
    return [(p.get("x"), p.get("y")) for p in w] == ROUTE and all(
        p.get("frame") == "map" and p.get("yaw") is None and p.get("z") == -.48 for p in w)


async def observe():
    import rclpy
    import websockets
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage

    rclpy.init(args=[])
    node = rclpy.create_node("timing_observer", parameter_overrides=[
        Parameter("use_sim_time", value=True)])
    epoch = 0
    active = False
    last_guard = None
    last = {}
    last_source = {}

    def sample(name, info, stamp=None):
        source = info.get("source_timestamp") if isinstance(info, dict) else getattr(info, "source_timestamp", None)
        ros = node.get_clock().now().nanoseconds
        age = None
        if stamp is not None and ros:
            age = (ros - (stamp.sec * 10**9 + stamp.nanosec)) / 1e9
        now = time.monotonic()
        gap = now-last.get(name, now)
        last[name] = now
        source_gap = None
        if source:
            delta = (source-last_source.get(name, source))*1e-9
            last_source[name] = source
            if delta > .1 and name in COMMANDS:
                source_gap = delta
        emit("sample", name=name, source=source, ros=ros, age=age, dds_gap=source_gap,
             epoch=epoch if active else None, gap=gap if gap > .1 and name in COMMANDS else None)

    def handler(name):
        def receive(msg, info):
            nonlocal epoch, active, last_guard
            if name == "tf":
                for tf in msg.transforms:
                    pair = tf.header.frame_id.strip("/") + ">" + tf.child_frame_id.strip("/")
                    if pair in ("map>odom", "odom>base_nav", "odom>base_link", "odom>base_footprint"):
                        sample(pair, info, tf.header.stamp)
            elif name == "guard":
                data = json.loads(msg.data)
                status = (data["latched"], data["reason"])
                if status != last_guard:
                    emit("guard", latched=status[0], reason=status[1], first=data.get("first_fault"))
                    last_guard = status
            else:
                if name == "intent" and active != msg.data:
                    epoch += 1
                    active = msg.data
                    emit("intent", active=active)
                sample(name, info, msg.header.stamp if hasattr(msg, "header") else None)
        return receive

    for name, kind, topic in [
        ("controller", Twist, "/cmd_vel_nav"), ("smoother", Twist, "/cmd_vel_smoothed"),
        ("selected", Twist, "/niihan/cmd_vel/selected"), ("safe", Twist, "/niihan/cmd_vel/safe"),
        ("intent", Bool, "/niihan/api/motion_intent"), ("health", Bool, "/niihan/motion_permitted"),
        ("lease", Bool, "/niihan/api/control_permitted"), ("policy", String, "/niihan/api/speed_policy"),
        ("identity", String, "/niihan/slam/status"), ("tf", TFMessage, "/tf"),
        ("glim", Odometry, "/glim_ros/odom"), ("odom", Odometry, "/odom"),
        ("wheel", Odometry, "/niihan/wheel/odom"), ("scan", LaserScan, "/niihan/navigation/scan"),
        ("guard", String, "/simulation_motion_gateway/guard_status")]:
        node.create_subscription(kind, topic, handler(name), qos_profile_sensor_data)

    async def dashboard():
        async with websockets.connect("ws://127.0.0.1:8081", compression=None, max_size=8<<20) as ws:
            await ws.send(json.dumps(dict(action="authenticate", principal="observer",
                token=Path("/data/credentials/observer.token").read_text().strip(), stream="sim-control-v1")))
            if not json.loads(await asyncio.wait_for(ws.recv(), 5)).get("success"):
                raise RuntimeError("Observer authentication failed")
            previous = None
            while True:
                msg = json.loads(await asyncio.wait_for(ws.recv(), 5))
                if msg.get("type") != "telemetry":
                    continue
                mission = msg["mission"]
                if not matches(mission):
                    raise RuntimeError("Write the specified five map waypoints before recording")
                state = mission["state"]
                if previous is None:
                    if not str(msg["slam"].get("environment_id", "")).startswith("testyard-sim-"):
                        raise RuntimeError("Testyard only")
                    if state != "READY" or not msg["motion_guard"].get("fresh") or msg["motion_guard"]["latched"]:
                        raise RuntimeError("Require READY mission and fresh reset guard at start")
                    print("Route verified. Start the reviewed mission from the dashboard.", file=sys.stderr)
                if state != previous:
                    emit("mission", state=state, reached=sum(
                        p["status"] == "COMPLETED" for p in mission["waypoints"]))
                    previous = state

    monitoring = asyncio.create_task(dashboard())
    try:
        emit("start", route=ROUTE)
        deadline = time.monotonic() + DURATION
        while time.monotonic() < deadline and rclpy.ok():
            if monitoring.done():
                monitoring.result()
                raise RuntimeError("Observer disconnected")
            rclpy.spin_once(node, timeout_sec=.002)
            await asyncio.sleep(0)
        emit("end")
    finally:
        monitoring.cancel()
        await asyncio.gather(monitoring, return_exceptions=True)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--diagnostics", action="store_true", required=True)
    args = parser.parse_args()
    args.directory.mkdir(parents=True, exist_ok=False)
    compose = ["docker", "compose", "-f", "compose.simulation.yaml"]
    run = compose + ["exec", "-T", "testyard"]
    image = subprocess.check_output(compose + ["ps", "-q", "testyard"], text=True).strip()
    if not image:
        raise SystemExit("Start Testyard first")
    metadata = subprocess.check_output(["docker", "inspect", "--format",
        "{{.Image}} {{.State.StartedAt}}", image])
    (args.directory / "image.txt").write_bytes(metadata)
    since = int(time.time())
    with (args.directory / "trace.jsonl").open("wb") as trace:
        try:
            subprocess.run(run + ["bash", "-c",
                "source /opt/ros/jazzy/setup.bash && source /opt/niihan/scripts/environment.sh && "
                "source /opt/niihan/install/local_setup.bash && exec python3 -u - --inside"],
                input=Path(__file__).read_bytes(), stdout=trace, check=True, timeout=DURATION+45)
        finally:
            with (args.directory / "container.log").open("wb") as logs:
                subprocess.run(["docker", "logs", "--timestamps", "--since", str(since), image],
                               stdout=logs, stderr=subprocess.STDOUT, check=True)
    if metadata != subprocess.check_output(["docker", "inspect", "--format",
            "{{.Image}} {{.State.StartedAt}}", image]):
        raise SystemExit("Container restarted. Discard this run.")
    (args.directory / "complete").touch()


if __name__ == "__main__":
    if sys.argv[1:] == ["--inside"]:
        asyncio.run(observe())
    else:
        main()
