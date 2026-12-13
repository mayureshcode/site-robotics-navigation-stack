#!/usr/bin/env bash
# Integration preview only. External sensor streams required; physical actuation disabled.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${NIIHAN_API_SECURITY_CONFIG:?Set path to the private API digest configuration}"
: "${NIIHAN_API_STATE_DIR:?Set persistent writable API state directory}"
test -r "$NIIHAN_API_SECURITY_CONFIG"
mkdir -p "$NIIHAN_API_STATE_DIR"
source /opt/ros/jazzy/setup.bash
source "$root/scripts/environment.sh"
if [[ -f "$root/.deps/glim-install/local_setup.bash" ]]; then
    source "$root/.deps/glim-install/local_setup.bash"
fi
source "$root/install/local_setup.bash"
for argument in "$@"; do
    case "$argument" in
        industrial_mode:=*|dashboard:=*|nav2_autostart:=*|nav2_config:=*)
            echo "Reserved launch argument: $argument" >&2; exit 2;;
    esac
done
share="$(ros2 pkg prefix --share niihan_slam)"
exec ros2 launch niihan_slam navigation_preview.launch.py \
    industrial_mode:=true dashboard:=true nav2_autostart:=false \
    nav2_config:="$share/config/nav2_dynamic_avoidance_jazzy.yaml" "$@"
