#!/usr/bin/env bash
# Simulation only; all ROS and Gazebo traffic stays inside this container.
set -eo pipefail
scene="$1"
export ROS_DOMAIN_ID=190 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="site-sim-$scene" DISPLAY=:99 QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1
umask 077
root=/opt/niihan
sim=/opt/site-sim
case "$scene" in
  seaport) pkg=niihan_description; overlay=seaport; world=site_robotics_seaport.sdf; prefix=niihan; x=-10.0; y=0.0; robot_args=();;
  warehouse) pkg=warehouse_description; overlay=warehouse; world=warehouse_surveillance.sdf; prefix=warehouse; x=-12.0; y=0.0; robot_args=();;
  hospital) pkg=warehouse_description; overlay=warehouse; world=hospital_site.sdf; prefix=warehouse; x=0.0; y=-0.8; robot_args=(robot_xacro:=hospital_compact_rover.urdf.xacro robot_name:=hospital_rover);;
  *) echo "Unknown scene: $scene" >&2; exit 2;;
esac
source /opt/ros/jazzy/setup.bash
source "$root/scripts/environment.sh"
source "$root/install/local_setup.bash"
mkdir -p /data/maps /data/api /data/datasets
if [[ ! -d /data/credentials ]]; then
  python3 "$root/scripts/create_api_credentials.py" /data/credentials
fi
test -s /data/credentials/operator.token
test -s /data/credentials/security.json
if [[ ! -s /data/vnc.pass ]]; then
  openssl rand -hex 4 > /data/vnc.pass
fi
run="/data/runs/$(date -u +%Y%m%dT%H%M%S)-$$"
mkdir -p "$run"
ln -s /data/credentials "$run/credentials"
cp -r "$(ros2 pkg prefix --share niihan_slam)/config" "$run/glim"
python3 "$sim/scripts/configure.py" "$run/glim" "$scene"
printf '%s\n' "SITE container simulation: $scene; see GLIM configuration for simulated calibration" > "$run/site_identity.txt"
sha256sum "$sim/vendor/manifest.json" >> "$run/site_identity.txt"
mkdir -p "$HOME/robotics_delivery/site-robotics-hardened"
printf '%s\n' "$run" > "$HOME/robotics_delivery/site-robotics-hardened/.active_run"
pids=()
start() { setsid "$@" & pids+=("$!"); }
cleanup() {
  trap - EXIT INT TERM
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  sleep 3
  for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start Xvfb :99 -screen 0 1600x900x24 -nolisten tcp
for i in {1..40}; do xdpyinfo >/dev/null 2>&1 && break; sleep .5; done
xdpyinfo >/dev/null
start openbox
x11vnc -storepasswd "$(cat /data/vnc.pass)" /data/vnc.auth >/dev/null
start x11vnc -display :99 -localhost -rfbport 5900 -rfbauth /data/vnc.auth -forever -shared
start websockify --web /usr/share/novnc 0.0.0.0:6080 127.0.0.1:5900
start socat TCP-LISTEN:18080,bind=0.0.0.0,reuseaddr,fork TCP:127.0.0.1:8080
start socat TCP-LISTEN:18081,bind=0.0.0.0,reuseaddr,fork TCP:127.0.0.1:8081
# Simulator gets its own description overlay, core is never overwritten.
start bash -c 'source "$1/local_setup.bash"; shift; exec ros2 launch "$@"' _ \
  "$sim/install/$overlay" "$pkg" "${pkg%_description}_gazebo.launch.py" \
  "world:=$world" external_stack:=true minimal_sensors:=true mapping:=false launch_nav2:=false \
  vortex_3d:=false cliff_detect:=false rqt_cam:=false patrol:=false headless:=false seed:=42 \
  "spawn_x:=$x" "spawn_y:=$y" "${robot_args[@]}"
timeout 180s ros2 topic echo /clock --once >/dev/null
timeout 180s ros2 topic echo "/$prefix/imu/data" --once --qos-reliability best_effort >/dev/null
timeout 180s ros2 topic echo "/$prefix/sensors/unitree_lidar/points" --once --qos-reliability best_effort --field header >/dev/null
start python3 "$sim/scripts/sensor_relay.py" "$prefix"
start bash "$root/scripts/run_industrial_preview.sh" use_sim_time:=true mode:=mapping \
  "environment_id:=$scene-simulation" cloud_topic:=/niihan/raw/lidar/points \
  navigation_scan_topic:=/niihan/navigation/scan "glim_config_dir:=$run/glim" \
  "site_identity_file:=$run/site_identity.txt" map_directory:=/data/maps \
  guard_status_topic:=/simulation_motion_gateway/guard_status
start ros2 run niihan_bringup motion_gateway --ros-args \
  -r __node:=simulation_motion_gateway -p use_sim_time:=true -p drive_enabled:=true \
  -p hardened_mode:=true -p require_control_lease:=true -p require_spatial_policy:=true \
  -r /niihan/cmd_vel:=/niihan/cmd_vel/safe -r /niihan/drive/cmd_vel:=/niihan/simulation/drive/cmd_vel
start python3 "$sim/vendor/adapters/$overlay.py"
start rviz2 --ros-args -p use_sim_time:=true
echo "Open http://localhost:8080 and http://localhost:6080/vnc.html"
echo "Nav2 intentionally inactive until readiness checks and explicit operator activation."
wait -n "${pids[@]}"
