#!/usr/bin/env bash
# Integration preview only. External sensor streams required; physical actuation disabled.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${NIIHAN_API_SECURITY_CONFIG:?Set path to the private API digest configuration}"
: "${NIIHAN_API_STATE_DIR:?Set persistent writable API state directory}"
require_file() {
    [[ -f "$1" && -r "$1" && -s "$1" ]] || { echo "Missing, empty or unreadable file: $1" >&2; exit 2; }
}
require_file "$NIIHAN_API_SECURITY_CONFIG"
mkdir -p "$NIIHAN_API_STATE_DIR"
require_file /opt/ros/jazzy/setup.bash
require_file "$root/scripts/environment.sh"
require_file "$root/install/local_setup.bash"
source /opt/ros/jazzy/setup.bash
source "$root/scripts/environment.sh"
if [[ -f "$root/.deps/glim-install/local_setup.bash" ]]; then
    source "$root/.deps/glim-install/local_setup.bash"
fi
source "$root/install/local_setup.bash"
declare -A seen=()
arguments=()
for argument in "$@"; do
    [[ "$argument" =~ ^[a-z][a-z0-9_]*:=.+$ ]] || { echo 'Expected name:=value' >&2; exit 2; }
    key="${argument%%:=*}"
    value="${argument#*:=}"
    case "$key" in
        industrial_mode|dashboard|nav2_autostart)
            echo "Reserved launch argument: $key" >&2; exit 2;;
        topics_file|node_params_file|pi_config_dir|robot_model_urdf|glim_config_dir|site_identity_file|tuning_dir|timing_config_dir|timing_diagnostics|navigation_scan_topic|use_sim_time|mode|environment_id|map_directory|map_file|cloud_topic|nav2_config|initial_x|initial_y|initial_yaw|guard_status_topic) ;;
        *) echo "Unknown preview argument: $key" >&2; exit 2;;
    esac
    if [[ -n "${seen[$key]+set}" ]]; then
        [[ "${seen[$key]}" == "$value" ]] || { echo "Conflicting duplicate argument: $key" >&2; exit 2; }
        continue
    fi
    seen[$key]="$value"
done
# Accept redundant Rev2 file arguments only if they point to the same managed files.
declare -A managed=([topics_file]=topics.yaml [node_params_file]=ros_nodes.yaml
    [timing_config_dir]=bringup [nav2_config]=nav2/nav2.yaml [tuning_dir]=tuning
    [glim_config_dir]=glim [site_identity_file]=site_identity.txt)
for key in "${!seen[@]}"; do
    if [[ -n "${seen[pi_config_dir]}" && -n "${managed[$key]}" ]]; then
        [[ "${seen[$key]}" == "${seen[pi_config_dir]}/${managed[$key]}" ]] || {
            echo "$key conflicts with pi_config_dir" >&2; exit 2;
        }
        continue
    elif [[ "$key" == topics_file || "$key" == node_params_file ]]; then
        echo "Use pi_config_dir for $key" >&2; exit 2
    fi
    arguments+=("$key:=${seen[$key]}")
done
if [[ -n "${seen[pi_config_dir]}" ]]; then
    cfg="${seen[pi_config_dir]}"
    for file in topics.yaml ros_nodes.yaml site_identity.txt bringup/hardware_pi5.yaml nav2/nav2.yaml \
                tuning/{odometry,ekf,sensor_params,robot_params}.yaml glim/{config,config_ros,config_sensors}.json; do
        require_file "$cfg/$file"
    done
    require_file "${seen[robot_model_urdf]:-$cfg/robot/robot_model.urdf.xacro}"
    echo "Reading validated Pi configuration from $cfg"
else
    : "${seen[glim_config_dir]:?Specify glim_config_dir or pi_config_dir}"
    : "${seen[site_identity_file]:?Specify site_identity_file or pi_config_dir}"
    require_file "${seen[site_identity_file]}"
    require_file "${seen[glim_config_dir]}/config.json"
fi
echo "Jazzy overlay $root/install. Physical drive disabled. Effective mode and routes follow validation."
exec ros2 launch niihan_slam navigation_preview.launch.py \
    industrial_mode:=true dashboard:=true nav2_autostart:=false "${arguments[@]}"
