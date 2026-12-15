# Unified Docker simulation — integration candidate

The original root Dockerfile, root compose.yaml, and deploy/pi5 remain unchanged. This branch adds a Linux-container simulation image for Windows Docker Desktop (WSL2), macOS Docker Desktop (Intel/Apple Silicon), and Ubuntu Docker Engine + Compose v2. Only one simulation environment at a time is supported because loopback ports are shared. No host ROS, Python, Gazebo, or X server is required for consumers after the source bundle is imported and committed. Internet is needed for the first build; no production hardware or host device passthrough is supported by this image.

## Maintainer: import the actual local sources once

From your Ubuntu workstation, at repository root:

    python3 scripts/import_simulation.py
    git status --short
    git diff --stat

The importer reads only selected description packages, original guarded simulation drive adapters, and the existing hospital dataset tool. It requires the actual latest hospital world, compact rover and GLB. It deliberately fails rather than substitutes an obsolete environment or copies credentials, bags, or absolute host paths. Use --help for custom locations. Review all imported files and redistribution permissions before adding simulation/vendor to this private repo. GitHub rejects individual files above 100 MB; the importer stops above 95 MiB. Do not commit data, private tokens, or client assets to a public repository. If assets are in Git LFS, consumers must download them before building.

The public warehouse world previously reviewed contained a temporary collision floor; the exact local collision geometry must be inspected before claiming validated navigation. Do not treat visible meshes as proof of collision geometry. Extra obstacle GLBs and runtime-spawned obstacles are not automatically imported or inserted by this initial implementation.

## Build and launch

After import and commit, use these commands from a clean clone:

    docker compose -f compose.simulation.yaml config
    docker compose -f compose.simulation.yaml up --build hospital

For other environments replace hospital with warehouse or seaport. Run down before switching:

    docker compose -f compose.simulation.yaml down

The first build compiles pinned GLIM/GTSAM dependencies for the host architecture and may need substantial disk space and memory. CPU/Mesa software rendering is the baseline; no identical real-time performance across platforms is claimed. On Docker Desktop allocate sufficient RAM and CPU. The stack runs under an unprivileged UID, uses isolated container networking, and publishes only host-loopback ports.

Open http://localhost:6080/vnc.html for Gazebo and RViz, and http://localhost:8080 for the navigation dashboard.

Retrieve per-environment passwords privately (never send them in chat):

    docker compose -f compose.simulation.yaml exec hospital cat /data/vnc.pass
    docker compose -f compose.simulation.yaml exec hospital cat /data/credentials/operator.token

The dashboard remains authenticated; browser desktop uses VNC authentication. Do not publish these ports to a LAN or internet. The software is intended only for a trusted local workstation.

## Startup and safe operation

    docker compose -f compose.simulation.yaml exec hospital bash /opt/site-sim/scripts/check.sh
    docker compose -f compose.simulation.yaml exec hospital bash /opt/site-sim/scripts/activate_nav2.sh

The second command requests lifecycle startup only. It does not clear E-stop, approve a boundary, reset the motion guard, acquire control, or send a goal. Review actual TF/map pose, geometry, health, and lifecycle status; authenticate, acquire control and approve the boundary in the dashboard. Clear stop/reset the simulation guard only after readiness and safety review. The original motion-gateway requirements remain intact. Startup can fail if GLIM or other components fail. The known POSE_DISCONTINUITY fault is not bypassed. Do not authorize movement if localization is invalid.

## Hospital dataset

The existing recorder is included after import. Recordings, maps, API state and credentials remain in per-environment Docker named volumes. Teach a map-bound route only after localization is healthy:

    docker compose -f compose.simulation.yaml exec hospital bash /opt/site-sim/scripts/record.sh --scenario mixed --teach-route --route /data/mixed-route.json

Then release browser control and run:

    docker compose -f compose.simulation.yaml exec hospital bash /opt/site-sim/scripts/record.sh --scenario mixed --route /data/mixed-route.json --profile rgb --duration 20 --video --output /data/datasets

The existing recorder still requires operator scene approval and map-bound waypoints. It does not yet implement automatic whole-hospital coverage or a hard 1.5 GB cap. Duration is a minimum, not an upper limit. Inspect space and exported video. Export nonsecret data with:

    docker compose -f compose.simulation.yaml cp hospital:/data/datasets ./hospital-datasets

Do not use down -v unless you intend to remove persistent data.

## Verification matrix — pending actual Docker builds

| Host | Architecture | Build | Live sensor/map | Navigation and stop/resume | Recording |
|---|---|---|---|---|---|
| Ubuntu 24.04 | amd64 | Pending | Pending | Pending | Pending |
| Windows + WSL2 | amd64 | Pending | Pending | Pending | Pending |
| macOS Apple Silicon | arm64 | Pending | Pending | Pending | Pending |
| macOS Intel | amd64 | Pending | Pending | Pending | Pending |

The existing Pi 5 core image was previously built and smoke tested, not this simulation extension. This branch is not a production release. Before distribution, test each world with actual collision meshes; verify GLIM TF, scan, camera, odometry, guard, navigation goals and blocked corridor response; confirm bag/video output and data persistence. Do not report cross-platform compatibility until each relevant host test has passed. Publish multi-architecture images only after validation.

## Design notes

The full simulation Dockerfile derives its build/runtime stages from the existing pinned core Dockerfile and adds Gazebo Harmonic via ros-jazzy-ros-gz, RViz, MCAP and a browser-accessible Xvfb/noVNC desktop. The core ROS package prefix and older description-package prefixes are separate; only the Gazebo launch process sources the simulation overlay. No physical drive output is enabled in the core preview. An isolated simulation-only gateway and the imported watchdog drive adapter provide Gazebo-only command execution. The simulator and core use simulation time and domain 190. The GLIM rviz publisher extension is enabled for ROS data output, with the compact hospital lidar/IMU extrinsics set for that scene. Calibration and spawn positions for all scenes still require verification against actual source models.
