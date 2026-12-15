# Seaport Docker simulation — engineering integration candidate

Only the internship seaport simulator is included. The root Dockerfile, core
navigation stack and Raspberry Pi hardware preview remain separate. No physical
actuation or device passthrough is supported by this simulation image.

## Build and start

Use Docker Engine or Docker Desktop with Compose v2. From the repository root:

    python3 docker/simulation/verify_bundle.py simulation/vendor
    docker compose -f compose.simulation.yaml config --services
    docker compose -f compose.simulation.yaml build --build-arg NIIHAN_BUILD_JOBS=1 seaport
    docker compose -f compose.simulation.yaml up --no-build seaport

The default is headless EGL sensor rendering with Gazebo and RViz GUI windows
disabled. On Apple Silicon use DOCKER_DEFAULT_PLATFORM=linux/arm64 for the
build. To use the optional GUI on a capable host:

    NIIHAN_HEADLESS=false docker compose -f compose.simulation.yaml up --no-build seaport

Dashboard: http://localhost:8080. In GUI mode only, desktop:
http://localhost:6080/vnc.html. Retrieve credentials privately:

    docker compose -f compose.simulation.yaml exec seaport cat /data/credentials/operator.token
    docker compose -f compose.simulation.yaml exec seaport cat /data/vnc.pass

Ports are loopback-only. Never disclose tokens or expose these ports publicly.

## Readiness and acceptance

    docker compose -f compose.simulation.yaml exec seaport bash /opt/site-sim/scripts/check.sh

This checks message availability, not correctness. Inspect ground-truth pose,
LiDAR point distances, GLIM output, map/TF and health. A new ground collision
plane at z=0 is a simulation-support candidate; verify resting pose and visual
ground alignment. The imported seaport GLB remains visual-only, and physical
container/obstacle collision geometry and navigation safety tests are still
pending. Do not infer collision protection from visible meshes.

Only after valid mapping, sensor and pose checks, request simulation lifecycle
startup:

    docker compose -f compose.simulation.yaml exec seaport bash /opt/site-sim/scripts/activate_nav2.sh

This does not authorize motion, clear stop, acquire control or reset the guard.
Follow docs/PHYSICAL_DEPLOYMENT_HARDENING.md and the secure API procedure.
No movement during invalid localization. Keep the operator stop engaged until
the test environment and safety prerequisites are reviewed.

Stop without deleting persistent data:

    docker compose -f compose.simulation.yaml down

Changed vendor manifests generate a new identity-bound map environment ID.
Previous maps are not migrated or overwritten. Do not use down -v unless
intentional deletion of persistent data is required.

## Status

Apple Silicon ARM64 build and raw sensor publication were observed on the
preceding revision. GLIM did not initialize because the available LiDAR
returns were too close. The missing ground support is a candidate cause, not
yet confirmed by runtime ground-truth evidence. The revised image, LiDAR
quality, SLAM, mapping, navigation, and obstacle response require validation.
AMD64 Linux/Windows and other Mac builds also require their own validation.
This is not a hardware release.

## Maintainer notes

The vendor bundle is imported with scripts/import_simulation.py. Review
redistribution permissions and the active SDF after re-import; do not lose
the ground-support fix. Verify the SHA-256 manifest and commit only approved
assets. Do not commit maps, credentials, bags or private tokens.
