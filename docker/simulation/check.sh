#!/usr/bin/env bash
# Read-only readiness check. No motion or safety resets.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
for t in /clock /niihan/raw/lidar/points /niihan/imu/data /niihan/wheel/odom /odom /niihan/navigation/scan /map; do
  printf '\nChecking %s\n' "$t"
  timeout 25s ros2 topic echo "$t" --once --qos-reliability best_effort >/dev/null
done
timeout 8s ros2 topic echo /niihan/health --once --full-length
timeout 8s ros2 topic echo /simulation_motion_gateway/guard_status --once --full-length
for node in controller_server planner_server bt_navigator collision_monitor; do
  timeout 8s ros2 lifecycle get "/$node"
done
curl -fsS http://127.0.0.1:8080/ >/dev/null
echo "Streams and dashboard HTTP verified; review health, map pose, lifecycle and guard status before motion."
