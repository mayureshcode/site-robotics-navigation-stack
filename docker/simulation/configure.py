"""Configure simulated GLIM publisher extension; never use for physical hardware."""
import json
import sys
from pathlib import Path
root = Path(sys.argv[1])
scene = sys.argv[2]
p = root / "config_ros.json"
d = json.loads(p.read_text())
d["glim_ros"]["extension_modules"] = ["librviz_viewer.so"]
p.write_text(json.dumps(d, indent=2))
if scene == "hospital":
    p = root / "config_sensors.json"
    d = json.loads(p.read_text())
    d["sensors"]["T_lidar_imu"] = [0.1, 0.0, -0.43, 0.0, 0.0, 0.0, 1.0]
    p.write_text(json.dumps(d, indent=2))
