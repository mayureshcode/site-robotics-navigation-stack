#!/usr/bin/env bash
# Run on the build host (Apple Silicon Mac recommended).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
[[ -z "$(git status --porcelain --untracked-files=no)" ]] || { echo 'Commit tracked changes before packaging.' >&2; exit 1; }
revision="$(git rev-parse HEAD)"
output="${1:-$HOME/Desktop/SiteRobotics_Pi5_${revision:0:7}}"
[[ ! -e "$output" ]] || { echo "Output already exists: $output" >&2; exit 1; }
image=site-robotics-navigation:pi5-commissioning-v3-arm64
work="$(mktemp -d)"
container=""
cleanup() {
    if [[ -n "$container" ]]; then docker rm -f "$container" >/dev/null 2>&1 || true; fi
    rm -rf "$work"
}
trap cleanup EXIT
git archive "$revision" | tar -xf - -C "$work"
docker buildx build --platform linux/arm64 --build-arg NIIHAN_BUILD_JOBS=2 --label "org.opencontainers.image.revision=$revision" --progress=plain --load -t "$image" "$work"
[[ "$(docker image inspect "$image" --format '{{.Os}}/{{.Architecture}}')" == linux/arm64 ]]
docker run --rm --platform linux/arm64 --entrypoint /bin/bash "$image" -ec '
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
for pkg in xacro robot_state_publisher glim glim_ros niihan_bringup niihan_description niihan_dashboard niihan_slam nav2_bringup robot_localization; do ros2 pkg prefix "$pkg"; done
test -f /opt/niihan/install/share/niihan_dashboard/web/js/dashboard.js
'
# Check both physical-clock modes with isolated networking and no external I/O.
python3 "$work/deploy/pi5/prepare_config.py" bundle "$work" "$work/reference_config"
cp -R "$work/reference_config" "$work/smoke_config"
python3 "$work/tests/odometry/pi_fixture.py" "$work/smoke_config"
python3 "$work/scripts/create_api_credentials.py" "$work/smoke_credentials"
cp "$work/smoke_credentials/security.json" "$work/smoke_config/security.json"
# Temporary digest-only test config readable by the non-root container.
chmod 0644 "$work/smoke_config/security.json"
for operating in hardware_preview hardware_commissioning; do
python3 - "$work/smoke_config/bringup/hardware_pi5.yaml" "$operating" <<'PYMODE'
from pathlib import Path
import sys, yaml
profile = Path(sys.argv[1])
data = yaml.safe_load(profile.read_text())
data["operating_mode"] = sys.argv[2]
profile.write_text(yaml.safe_dump(data))
PYMODE
container="$(docker run -d --network none --platform linux/arm64 --mount "type=bind,source=$work/smoke_config,target=/config,readonly" -e ROS_DOMAIN_ID=190 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "$image" use_sim_time:=false mode:=mapping environment_id:=smoke pi_config_dir:=/config map_directory:=/data/maps)"
probe='import asyncio, json, sys, urllib.request, websockets
token = sys.stdin.read().strip()
async def main():
    with urllib.request.urlopen("http://127.0.0.1:8080", timeout=3) as response:
        assert response.status == 200
    async with websockets.connect("ws://127.0.0.1:8081", open_timeout=3) as ws:
        await ws.send(json.dumps({"action":"authenticate","principal":"observer","token":token}))
        auth = json.loads(await asyncio.wait_for(ws.recv(), 5))
        assert auth["success"] and auth["role"] == "viewer" and auth["clock_type"] == "ros_system"
        assert auth["operating_mode"] == sys.argv[1]
        async def telemetry():
            while True:
                msg = json.loads(await ws.recv())
                if msg.get("type") == "telemetry":
                    assert msg["clock_type"] == "ros_system"
                    guard = msg["motion_guard"]
                    if not guard or not guard.get("fresh"):
                        continue
                    assert msg["operating_mode"] == sys.argv[1] and msg["estop"]
                    assert not guard["enabled"] and guard["latched"] and not guard["prerequisites"]
                    assert guard["command"] == [0, 0]
                    return
        await asyncio.wait_for(telemetry(), 5)
asyncio.run(main())'
ok=false
for _ in $(seq 1 30); do
    if docker exec -i "$container" python3 -c "$probe" "$operating" < "$work/smoke_credentials/observer.token" 2>"$work/probe-error.log"; then ok=true; break; fi
    if [[ "$(docker inspect --format '{{.State.Running}}' "$container")" != true ]]; then break; fi
    sleep 2
done
if [[ "$ok" != true ]]; then
    cat "$work/probe-error.log" >&2
    docker logs "$container" >&2
    echo 'Headless dashboard startup check failed; no handover archive exported.' >&2
    exit 1
fi
docker exec "$container" bash -ec '
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
timeout 15 ros2 topic echo --once --qos-durability transient_local /robot_description >/dev/null
for name in /lio_tf_filter /robot_state_publisher /local_ekf; do ros2 node info "$name" >/dev/null; done
'
docker stop --time 30 "$container" >/dev/null
docker logs "$container" >"$work/stop.log" 2>&1
if [[ "$(docker inspect --format '{{.State.ExitCode}}' "$container")" != 0 ]] ||
   grep -Ei 'FileNotFoundError|No such file.*niihan-nav-preview|Traceback \(most recent call last\)' "$work/stop.log"; then
    echo 'Unclean preview shutdown. Inspect process logs.' >&2
    exit 1
fi
docker rm "$container" >/dev/null
container=""
echo "Isolated $operating startup, observer and inhibited gateway check passed."
done
mkdir -p "$output"
cp "$work/deploy/pi5/"{README.md,manage.sh,compose.yaml,prepare_config.py} "$output/"
cp "$work/scripts/create_api_credentials.py" "$output/"
cp "$work/docs/"{TUNING,ODOMETRY,ODOMETRY_VALIDATION,PI5_V2_AUDIT,PI5_V2_VALIDATION,PI5_V3_PLAN,PI5_V3_GUIDE,PI5_V3_VALIDATION}.md "$output/"
cp -R "$work/reference_config" "$output/reference_config"
printf '%s\n' "$revision" > "$output/SOURCE_REVISION.txt"
docker save "$image" | gzip > "$output/site-robotics-navigation-arm64.tar.gz"
(
cd "$output"
if command -v sha256sum >/dev/null; then sha256sum site-robotics-navigation-arm64.tar.gz > SHA256SUMS.txt
else shasum -a 256 site-robotics-navigation-arm64.tar.gz > SHA256SUMS.txt; fi
)
echo "Handover package: $output"
echo 'Headless dashboard startup checked; full sensor/Nav2 and physical Pi validation still required.'
