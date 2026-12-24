#!/usr/bin/env bash
# Run on the build host (Apple Silicon Mac recommended).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
[[ -z "$(git status --porcelain --untracked-files=no)" ]] || { echo 'Commit tracked changes before packaging.' >&2; exit 1; }
revision="$(git rev-parse HEAD)"
output="${1:-$HOME/Desktop/SiteRobotics_Pi5_${revision:0:7}}"
[[ ! -e "$output" ]] || { echo "Output already exists: $output" >&2; exit 1; }
image=site-robotics-navigation:pi5-integration-arm64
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
for pkg in glim glim_ros niihan_bringup niihan_description niihan_dashboard niihan_slam nav2_bringup robot_localization; do ros2 pkg prefix "$pkg"; done
test -f /opt/niihan/install/share/niihan_dashboard/web/js/dashboard.js
'
# Verify a headless physical-clock preview with no external I/O or published ports.
mkdir -p "$work/smoke_config"
cp -R "$work/src/niihan_slam/config" "$work/smoke_config/glim"
# librviz_viewer.so exports GLIM ROS topics and TF even in the headless CPU build.
cp -R "$work/src/niihan_slam/tuning" "$work/smoke_config/tuning"
printf '%s\n' 'Uncalibrated headless startup test; no hardware attached.' > "$work/smoke_config/site_identity.txt"
python3 "$work/scripts/create_api_credentials.py" "$work/smoke_credentials"
cp "$work/smoke_credentials/security.json" "$work/smoke_config/security.json"
# Temporary digest-only test config readable by the non-root container.
chmod 0644 "$work/smoke_config/security.json"
container="$(docker run -d --platform linux/arm64 --mount "type=bind,source=$work/smoke_config,target=/config,readonly" -e ROS_DOMAIN_ID=190 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "$image" use_sim_time:=false mode:=mapping environment_id:=smoke tuning_dir:=/config/tuning glim_config_dir:=/config/glim site_identity_file:=/config/site_identity.txt map_directory:=/data/maps navigation_scan_topic:=/niihan/navigation/scan)"
probe='import asyncio, json, sys, urllib.request, websockets
token = sys.stdin.read().strip()
async def main():
    with urllib.request.urlopen("http://127.0.0.1:8080", timeout=3) as response:
        assert response.status == 200
    async with websockets.connect("ws://127.0.0.1:8081", open_timeout=3) as ws:
        await ws.send(json.dumps({"action":"authenticate","principal":"observer","token":token}))
        auth = json.loads(await asyncio.wait_for(ws.recv(), 5))
        assert auth["success"] and auth["role"] == "viewer" and auth["clock_type"] == "ros_system"
        async def telemetry():
            while True:
                msg = json.loads(await ws.recv())
                if msg.get("type") == "telemetry":
                    assert msg["clock_type"] == "ros_system"
                    return
        await asyncio.wait_for(telemetry(), 5)
asyncio.run(main())'
ok=false
for attempt in $(seq 1 30); do
    if docker exec -i "$container" python3 -c "$probe" < "$work/smoke_credentials/observer.token" 2>/dev/null; then ok=true; break; fi
    if [[ "$(docker inspect --format '{{.State.Running}}' "$container")" != true ]]; then break; fi
    sleep 2
done
if [[ "$ok" != true ]]; then
    docker logs --tail=100 "$container" >&2
    echo 'Headless dashboard startup check failed; no handover archive exported.' >&2
    exit 1
fi
docker rm -f "$container" >/dev/null
container=""
echo 'Physical-clock dashboard HTTP, observer authentication and telemetry smoke check passed.'
mkdir -p "$output"
cp "$work/deploy/pi5/"* "$output/"
cp "$work/scripts/create_api_credentials.py" "$output/"
cp "$work/docs/"{TUNING,ODOMETRY,ODOMETRY_VALIDATION}.md "$output/"
cp -R "$work/smoke_config/glim" "$output/reference_glim"
cp -R "$work/smoke_config/tuning" "$output/reference_tuning"
printf '%s\n' "$revision" > "$output/SOURCE_REVISION.txt"
docker save "$image" | gzip > "$output/site-robotics-navigation-arm64.tar.gz"
(
cd "$output"
if command -v sha256sum >/dev/null; then sha256sum site-robotics-navigation-arm64.tar.gz > SHA256SUMS.txt
else shasum -a 256 site-robotics-navigation-arm64.tar.gz > SHA256SUMS.txt; fi
)
echo "Handover package: $output"
echo 'Headless dashboard startup checked; full sensor/Nav2 and physical Pi validation still required.'
