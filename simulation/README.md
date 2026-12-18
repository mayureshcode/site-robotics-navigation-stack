# Seaport and testyard Docker simulation — engineering integration candidate

The original internship seaport simulator is preserved. A second, primitive-only
`testyard` scene uses the same robot, sensors, GLIM, navigation and dashboard
with collision-backed walls and obstacles. The root Dockerfile, core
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

## Lightweight testyard (no rebuild required with existing simulation image)

Stop the currently running service before switching: the two services share
localhost ports but each has its own data volume and Gazebo partition.

    docker compose -f compose.simulation.yaml down
    docker compose -f compose.simulation.yaml config --services
    docker compose -f compose.simulation.yaml up --no-build testyard

If the image is absent, first follow the build instructions above. Compose
mounts the updated startup script and testyard SDF read-only on the same
simulation image. The original seaport overlay and adapter are reused without
changing any core package. The testyard starts the rover at (0, 0) on a flat
20 x 16 m ground, surrounded by asymmetric primitive obstacles. Visual and
collision boxes have identical geometry; no external world assets are required.
The scene hash is included in its separate map identity, and testyard-data is
independent from seaport-data. Credentials are generated per volume.

    docker compose -f compose.simulation.yaml exec testyard cat /data/credentials/operator.token
    docker compose -f compose.simulation.yaml exec testyard bash /opt/site-sim/scripts/check.sh

Only if health is ready, scan ranges contain valid measurements and map/pose
and odometry are stable at rest, activate Nav2:

    docker compose -f compose.simulation.yaml exec testyard bash /opt/site-sim/scripts/activate_nav2.sh

This is an unvalidated regression scene, not a confirmed navigation or safety
release. Verify runtime and mission acceptance on your host. Do not clear
safety checks to compensate for a failed scan or localization. To return to
seaport, run down then up --no-build seaport. The seaport asset bundle and
its existing identity are unchanged.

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
