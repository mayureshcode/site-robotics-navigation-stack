#!/usr/bin/env bash
# Run as the commissioning account on the Pi, not inside a container.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
image=site-robotics-navigation:pi5-integration-arm64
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
    command -v python3 >/dev/null
    sha256sum -c SHA256SUMS.txt
    gzip -dc "$archive" | docker load
    check_image
    mkdir -p config/tuning data
    for f in reference_tuning/*.yaml; do
      dest="config/tuning/$(basename "$f")"
      if [[ ! -e "$dest" ]]; then install -m 0644 "$f" "$dest"; fi
    done
    if [[ ! -d config/glim ]]; then cp -R reference_glim config/glim; fi
    if [[ ! -e config/site_identity.txt ]]; then
      printf '%s\n' 'PI5 integration preview; reference configuration NOT hardware calibrated.' > config/site_identity.txt
    fi
    if [[ ! -e credentials/security.json ]]; then
      umask 077
      python3 create_api_credentials.py credentials
      umask 022
    fi
    test -f credentials/observer.token
    test -f credentials/operator.token
    # Only the digest configuration goes into the container, never plaintext tokens.
    sudo install -o root -g 10001 -m 0640 credentials/security.json config/security.json
    chmod 0755 config config/glim config/tuning
    sudo chown 10001:10001 data
    sudo chmod 0700 data
    echo 'Installed. Reference GLIM settings are for stationary startup only; calibrate before connecting live sensors.'
    ;;
  start)
    check_host
    check_image
    test -r config/site_identity.txt
    test -f config/security.json
    for f in config.json config_ros.json config_sensors.json; do test -r "config/glim/$f"; done
    for f in nav2_params robot_params sensor_params odometry ekf; do
      test -r "config/tuning/$f.yaml" || { echo "Missing config/tuning/$f.yaml" >&2; exit 2; }
    done
    "${compose[@]}" up -d --force-recreate --no-build --pull never
    "${compose[@]}" ps
    echo 'Physical drive disabled. Nav2 is not automatically activated.'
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
  token)
    cat credentials/observer.token
    ;;
  *)
    echo 'Usage: bash manage.sh {install|start|status|stop|token}'
    ;;
esac
