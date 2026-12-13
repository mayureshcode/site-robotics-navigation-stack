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
trap 'rm -rf "$work"' EXIT
git archive "$revision" | tar -xf - -C "$work"
docker buildx build --platform linux/arm64 --build-arg NIIHAN_BUILD_JOBS=2 --label "org.opencontainers.image.revision=$revision" --progress=plain --load -t "$image" "$work"
[[ "$(docker image inspect "$image" --format '{{.Os}}/{{.Architecture}}')" == linux/arm64 ]]
docker run --rm --platform linux/arm64 --entrypoint /bin/bash "$image" -ec '
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
for pkg in glim glim_ros niihan_bringup niihan_description niihan_dashboard niihan_slam nav2_bringup; do ros2 pkg prefix "$pkg"; done
test -f /opt/niihan/install/share/niihan_dashboard/web/js/dashboard.js
'
mkdir -p "$output"
cp "$work/deploy/pi5/"* "$output/"
cp "$work/scripts/create_api_credentials.py" "$output/"
cp -R "$work/src/niihan_slam/config" "$output/reference_glim"
printf '%s\n' "$revision" > "$output/SOURCE_REVISION.txt"
docker save "$image" | gzip > "$output/site-robotics-navigation-arm64.tar.gz"
(
cd "$output"
if command -v sha256sum >/dev/null; then sha256sum site-robotics-navigation-arm64.tar.gz > SHA256SUMS.txt
else shasum -a 256 site-robotics-navigation-arm64.tar.gz > SHA256SUMS.txt; fi
)
echo "Handover package: $output"
echo 'Image/package presence checked; full ROS startup and physical Pi validation still required.'
