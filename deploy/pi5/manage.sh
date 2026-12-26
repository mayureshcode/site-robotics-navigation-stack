#!/usr/bin/env bash
# Run as the commissioning account on the Pi, not inside a container.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
image=site-robotics-navigation:pi5-commissioning-v3-arm64
archive=site-robotics-navigation-arm64.tar.gz
compose=(docker compose -f compose.yaml)
check_host() {
    [[ "$(uname -s)" == Linux && "$(uname -m)" == aarch64 ]] || { echo 'Requires 64-bit ARM Linux on the Pi.' >&2; exit 1; }
    docker info >/dev/null
    docker compose version >/dev/null
}
check_image() {
    [[ "$(docker image inspect "$image" --format '{{.Os}}/{{.Architecture}}')" == linux/arm64 ]] || { echo 'Incorrect image architecture' >&2; exit 1; }
}
case "${1:-help}" in
  install)
    check_host
    python3 -c 'import yaml' || { echo 'Install python3-yaml on the Pi.' >&2; exit 2; }
    [[ "$#" == 1 || ( "$#" == 2 && "$2" == --migrate ) ]] || { echo 'Use install [--migrate]' >&2; exit 2; }
    sha256sum -c SHA256SUMS.txt
    gzip -dc "$archive" | docker load
    check_image
    mkdir -p data
    python3 prepare_config.py install reference_config config "${@:2}"
    if [[ ! -e credentials/security.json ]]; then
      if [[ -e config/security.json || -e credentials/observer.token || -e credentials/operator.token ]]; then
        echo 'Incomplete credentials. Restore the matching credential set from backup.' >&2
        exit 2
      fi
      umask 077
      python3 create_api_credentials.py credentials
      umask 022
    fi
    test -f credentials/observer.token
    test -f credentials/operator.token
    # Only the digest configuration goes into the container, never plaintext tokens.
    if [[ -e config/security.json ]]; then
      sudo cmp -s credentials/security.json config/security.json || {
        echo 'Digest mismatch. Restore matching site credentials without overwriting them.' >&2; exit 2;
      }
    else
      sudo install -o root -g 10001 -m 0640 credentials/security.json config/security.json
    fi
    sudo chown 10001:10001 data
    sudo chmod 0700 data
    echo 'Installed. Complete the measured model, footprint, GLIM and site identity before startup. See README.md.'
    ;;
  start)
    check_host
    check_image
    for file in topics.yaml ros_nodes.yaml site_identity.txt bringup/hardware_pi5.yaml nav2/nav2.yaml \
                tuning/{odometry,ekf,sensor_params,robot_params}.yaml glim/{config,config_ros,config_sensors}.json; do
      [[ -s "config/$file" ]] || { echo "Missing or empty config/$file" >&2; exit 2; }
    done
    [[ -s config/security.json ]] || { echo 'Missing config/security.json' >&2; exit 2; }
    "${compose[@]}" up -d --force-recreate --no-build --pull never
    for attempt in $(seq 1 30); do
      if "${compose[@]}" logs --no-color navigation-preview | grep 'NAVIGATION CONFIG VALIDATED mode='; then break; fi
      if [[ -z "$("${compose[@]}" ps -q --status running navigation-preview)" || "$attempt" == 30 ]]; then
        "${compose[@]}" logs --tail=60 navigation-preview >&2
        echo 'Navigation validation failed or timed out. Check the configuration and logs.' >&2
        exit 2
      fi
      sleep 1
    done
    "${compose[@]}" ps
    echo 'Startup disarmed. A healthy container only confirms service availability.'
    echo 'Review sensors, map and safety prerequisites before manual Nav2 activation.'
    echo "From your PC: ssh -N -o ExitOnForwardFailure=yes -L 8080:127.0.0.1:8080 -L 8081:127.0.0.1:8081 $(id -un)@<PI-IP>"
    echo "Pi addresses: $(hostname -I)"
    echo 'Open http://localhost:8080 on the PC after SSH connects; select Read-only observer.'
    echo 'Retrieve observer token privately on the Pi: bash manage.sh token'
    ;;
  status)
    "${compose[@]}" ps
    "${compose[@]}" logs --tail=60
    ;;
  stop)
    "${compose[@]}" stop
    ;;
  activate-nav2|save-map)
    check_host
    check_image
    # Fixed lifecycle and map endpoints only. Neither clears stop or arms the gateway.
    "${compose[@]}" exec -T navigation-preview bash -ec '
      source /opt/ros/jazzy/setup.bash
      source /opt/niihan/scripts/environment.sh
      source /opt/niihan/install/local_setup.bash
      if [[ "$1" == activate-nav2 ]]; then
        timeout 90 ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}"
        for node in controller_server planner_server bt_navigator collision_monitor velocity_smoother; do
          ros2 lifecycle get "/$node" | grep -F "active [3]"
        done
      else
        timeout 90 ros2 service call /niihan/slam/save_map std_srvs/srv/Trigger "{}"
      fi
    ' bash "$1"
    ;;
  token)
    case "${2:-observer}" in
      observer|operator) cat "credentials/${2:-observer}.token" ;;
      *) echo 'Select observer or operator' >&2; exit 2 ;;
    esac
    ;;
  *)
    echo 'Usage: bash manage.sh {install [--migrate]|start|status|stop|activate-nav2|save-map|token [observer|operator]}'
    ;;
esac
