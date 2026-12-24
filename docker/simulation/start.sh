#!/usr/bin/env bash
# Simulation only; all ROS and Gazebo traffic stays inside this container.
set -eo pipefail
scene="$1"
HEADLESS="${NIIHAN_HEADLESS:-true}"
case "$HEADLESS" in
  true|false) ;;
  *) echo "Invalid NIIHAN_HEADLESS: $HEADLESS" >&2; exit 2;;
esac
echo "[CONFIG] Headless mode: $HEADLESS"
export ROS_DOMAIN_ID=190 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="site-sim-$scene" DISPLAY=:99 QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1
# Limit contention from software rendering and numerical worker pools.
if [[ "$scene" == testyard && "$HEADLESS" == true ]]; then
  export LP_NUM_THREADS="${LP_NUM_THREADS:-4}" OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
  export OMP_NUM_THREADS="${OMP_NUM_THREADS:-2}" OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-PASSIVE}"
  export MKL_NUM_THREADS="${MKL_NUM_THREADS:-1}"
fi
umask 077
root=/opt/niihan
sim=/opt/site-sim
case "$scene" in
  seaport) pkg=niihan_description; overlay=seaport; world=site_robotics_seaport.sdf; prefix=niihan; x=-10.0; y=0.0; robot_args=();;
  testyard) pkg=niihan_description; overlay=seaport; world=site_robotics_testyard.sdf; prefix=niihan; x=0.0; y=0.0; robot_args=();;
  *) echo "Unknown scene: $scene" >&2; exit 2;;
esac
source /opt/ros/jazzy/setup.bash
source "$root/scripts/environment.sh"
source "$root/install/local_setup.bash"
diag="${NIIHAN_TIMING_DIAGNOSTICS:-false}"
case "$diag" in true|false) ;; *) echo "Invalid NIIHAN_TIMING_DIAGNOSTICS" >&2; exit 2;; esac
timing_dir="${NIIHAN_TIMING_CONFIG_DIR:-$(ros2 pkg prefix --share niihan_bringup)/config}"
preview_timing=()
gateway_timing=()
if [[ -r "$timing_dir/simulation.yaml" ]]; then
  python3 -c 'import sys; from niihan_bringup.timing_config import load_profile; load_profile(sys.argv[1], True)' "$timing_dir"
  preview_timing=("timing_diagnostics:=$diag" "timing_config_dir:=$timing_dir")
  gateway_timing=(-p "timing_diagnostics:=$diag" -p "timing_config_dir:=$timing_dir")
elif [[ "$diag" == true || -n "${NIIHAN_TIMING_CONFIG_DIR:-}" ]]; then
  echo "Missing timing profile. Rebuild simulation image or check mount." >&2
  exit 2
fi
# Fail before starting Gazebo or the simulation gateway on invalid host tuning.
tuning_dir="${NIIHAN_TUNING_DIR:-$(ros2 pkg prefix --share niihan_slam)/tuning}"
python3 -c 'import sys; from niihan_slam.tuning import load_tuning; load_tuning(sys.argv[1], True, "/niihan/raw/lidar/points", "/niihan/navigation/scan")' "$tuning_dir"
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
# The lightweight world is a separate read-only Compose mount, so hash it too.
if [[ "$scene" == "testyard" ]]; then
  sha256sum "$sim/install/$overlay/share/$pkg/worlds/$world" >> "$run/site_identity.txt"
fi
# Map directories are identity-bound; changed bundle must never reuse old maps.
identity_hash="$(sha256sum "$run/site_identity.txt" | cut -c1-16)"
environment_id="$scene-sim-$identity_hash"
echo "[CONFIG] Environment identity: $environment_id"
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
if [[ "$HEADLESS" == "false" ]]; then
  start Xvfb :99 -screen 0 1600x900x24 -nolisten tcp
  for i in {1..40}; do xdpyinfo >/dev/null 2>&1 && break; sleep .5; done
  xdpyinfo >/dev/null
  start openbox
  x11vnc -storepasswd "$(cat /data/vnc.pass)" /data/vnc.auth >/dev/null
  start x11vnc -display :99 -localhost -rfbport 5900 -rfbauth /data/vnc.auth -forever -shared
  start websockify --web /usr/share/novnc 0.0.0.0:6080 127.0.0.1:5900
fi
start socat TCP-LISTEN:18080,bind=0.0.0.0,reuseaddr,fork TCP:127.0.0.1:8080
start socat TCP-LISTEN:18081,bind=0.0.0.0,reuseaddr,fork TCP:127.0.0.1:8081
# Simulator gets its own description overlay, core is never overwritten.
start bash -c 'source "$1/local_setup.bash"; shift; exec ros2 launch "$@"' _ \
  "$sim/install/$overlay" "$pkg" "${pkg%_description}_gazebo.launch.py" \
  "world:=$world" external_stack:=true minimal_sensors:=true mapping:=false launch_nav2:=false \
  vortex_3d:=false cliff_detect:=false rqt_cam:=false patrol:=false "headless:=$HEADLESS" seed:=42 \
  "spawn_x:=$x" "spawn_y:=$y" "${robot_args[@]}"
# Explicit types avoid early ROS discovery failure; require real messages.
wait_for_topic() {
  local topic="$1" type="$2" deadline
  shift 2
  deadline=$((SECONDS + 180))
  echo "[WAIT] $topic"
  while (( SECONDS < deadline )); do
    if timeout 10s ros2 topic echo "$topic" "$type" --once \
        --qos-reliability best_effort "$@" >/dev/null 2>&1; then
      echo "[READY] $topic"
      return 0
    fi
    sleep 2
  done
  echo "[ERROR] Timed out waiting for $topic" >&2
  ros2 topic list -t || true
  return 1
}
wait_for_topic /clock rosgraph_msgs/msg/Clock
wait_for_topic "/$prefix/imu/data" sensor_msgs/msg/Imu --field header
wait_for_topic "/$prefix/sensors/unitree_lidar/points" sensor_msgs/msg/PointCloud2 --field header
start python3 "$sim/scripts/sensor_relay.py" "$prefix"
start bash "$root/scripts/run_industrial_preview.sh" "${preview_timing[@]}" use_sim_time:=true mode:=mapping \
  "environment_id:=$environment_id" cloud_topic:=/niihan/raw/lidar/points \
  navigation_scan_topic:=/niihan/navigation/scan "glim_config_dir:=$run/glim" \
  "site_identity_file:=$run/site_identity.txt" map_directory:=/data/maps \
  guard_status_topic:=/simulation_motion_gateway/guard_status
start ros2 run niihan_bringup motion_gateway --ros-args \
  -r __node:=simulation_motion_gateway -p use_sim_time:=true -p drive_enabled:=true "${gateway_timing[@]}" \
  -p hardened_mode:=true -p require_control_lease:=true -p require_spatial_policy:=true \
  -r /niihan/cmd_vel:=/niihan/cmd_vel/safe -r /niihan/drive/cmd_vel:=/niihan/simulation/drive/cmd_vel
start python3 "$sim/vendor/adapters/$overlay.py"
if [[ "$HEADLESS" == "false" ]]; then
  start rviz2 --ros-args -p use_sim_time:=true
  echo "Open http://localhost:6080/vnc.html for the simulation desktop."
fi
echo "Open http://localhost:8080 for the navigation dashboard."
echo "Nav2 intentionally inactive until readiness checks and explicit operator activation."
wait -n "${pids[@]}"
