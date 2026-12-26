# Site Robotics Navigation Stack

**Commissioning candidate. Hardware acceptance remains open.** Hardware boots disarmed and defaults to preview. Only the separate Pi commissioning profile can route protected commands to the external drive. Never attach a driver to an internal, simulation or preview topic.

## Pi 5 hardware commissioning v3

Start with the [Pi installation and upgrade guide](deploy/pi5/README.md). The first build creates the handover package. Further tuning uses host files and a restart. Measured mounts, footprint and calibration are required. New installs default to EKF with physical output disabled.

Read the [restriction audit and diagrams](docs/PI5_V3_PLAN.md), [commissioning and patrol guide](docs/PI5_V3_GUIDE.md) and [validation record](docs/PI5_V3_VALIDATION.md). Earlier checkpoint and preview sections below describe the baseline. Use the Pi deployment folder for v3.

## Odometry and host tuning

Start with the [Pi and simulation tuning guide](docs/TUNING.md). New configurations default to EKF (GLIM + wheel odometry) for simulation and stationary integration evaluation. GLIM-only remains the regression baseline; existing host-mounted tuning is preserved.
Review the [audit and TF diagrams](docs/ODOMETRY.md) and [test results and pending release checks](docs/ODOMETRY_VALIDATION.md) before evaluating wheel-only or fused output.
The industrial preview uses the packaged three-zone profile with a validated [host overlay](src/niihan_slam/tuning).
The checkpoint below predates these changes.

## Handover checkpoint

- Tested software revision: `c2052c1e8c29e1e9236a791fce12729670a9f98c`.
- Development branch: `feat/dynamic-obstacle-avoidance`.
- Original baseline: `main` (single-stop collision monitor retained).
- Development platform: Ubuntu 24.04, ROS 2 Jazzy, GLIM CPU, Nav2.
- Read the [handover release notes](docs/HANDOVER_RELEASE_NOTES_20261211.md) and [release gates](docs/RELEASE_GATES.md) before integration.

## Included modules

| Package | Role |
| --- | --- |
| niihan_slam | GLIM integration, map projection, saved localization, TF relay, Nav2 profiles |
| niihan_bringup | Sensor adaptation, health supervision, motion gateway |
| niihan_description | Robot description source, command arbitration and navigation launch |
| niihan_dashboard | Mission management, waypoints, operator monitoring and controls |

GLIM itself is a separately pinned dependency. The preview launch does not launch robot description, simulation or physical drivers; external I/O must supply calibrated TF, LiDAR, IMU, wheel odometry and drive health.

## Dynamic obstacle protection

The opt-in [three-zone Nav2 profile](src/niihan_slam/config/nav2_dynamic_avoidance_jazzy.yaml) implements velocity-dependent slowdown and caution polygons and a circular stop zone.

| Zone | Forward extent | Linear limit |
| --- | --- | --- |
| Slowdown | 1.50 m | 0.070 m/s |
| Caution | 1.00 m | 0.035 m/s |
| Stop | 0.60 m radius | 0 m/s |

All three zones published geometry in seaport simulation. Slowdown enforcement and clearance were observed; caution activation was observed. Caution enforcement, critical stopping, recovery and persistent obstacle rerouting remain to be verified. These are configured distances from base_nav, not physically validated braking distances.

The preview routes smoothed navigation, manual and recovery commands through command arbitration and collision monitoring before the disabled gateway:

```text
Command sources -> /niihan/cmd_vel/selected
                -> collision_monitor -> /niihan/cmd_vel/safe
                -> disabled preview gateway -> /niihan/preview/drive/cmd_vel
```

## Installation and initial checks

Resolve the pinned GLIM CPU dependencies against ROS 2 Jazzy, install the required Jazzy packages and record resolved versions before building. See [dependencies](docs/DEPENDENCIES.md) and [source provenance](SOURCE_PROVENANCE.json). Do not overlay the historical Humble Nav2/TF2 pins.

From the repository root, with suitable Python test dependencies installed:

```bash
bash scripts/verify_offline.sh
```

A clean build and regression run on the target controller are required. Source is not a prebuilt installation. Once the workspace and external dependencies are built and sourced, the motion-disabled entry point is:

```bash
ros2 launch niihan_slam navigation_preview.launch.py --show-args
```

For a simulation or bag-clock integration session, after providing the site-specific calibration and identity files:

```bash
ros2 launch niihan_slam navigation_preview.launch.py \
  use_sim_time:=true nav2_autostart:=false mode:=mapping \
  environment_id:=commissioning \
  glim_config_dir:=/path/to/calibrated/glim/config \
  site_identity_file:=/path/to/site_identity.txt \
  nav2_config:="$PWD/src/niihan_slam/config/nav2_dynamic_avoidance_jazzy.yaml" \
  cloud_topic:=/niihan/raw/lidar/points \
  navigation_scan_topic:=/niihan/navigation/scan \
  dashboard:=true
```

Replace placeholders with the actual external I/O configuration. Use simulation time only with a valid /clock source. Start lifecycle navigation only after verifying fresh odometry, scan and TF. Mapping mode and a new environment identity are required for a fresh site; saved localization requires a valid matching map. A dashboard is not a safety-rated emergency stop.

## Exclusions and deployment limitations

Gazebo, simulation worlds, standalone validation adapters, legacy STM32 firmware, motor drivers, training data, external dependency builds and Docker images are not included. Physical extrinsics, footprint, braking, sensor coverage, independent emergency stop, drive interface and target resource limits require commissioning. No autonomous stairs or unreviewed unknown-space exploration. The exact standalone hospital integration remains pending. Legacy scope documents are historical references, not current deployment instructions.

## Provenance and licensing

See [SOURCE_PROVENANCE.json](SOURCE_PROVENANCE.json), [dependencies.repos](dependencies.repos) and the original [LICENSE](LICENSE) for source revision, GLIM pins and license. GTSAM and gtsam_points pins are recorded separately. No formal release or deployment approval until applicable release gates pass.

## Industrial API integration candidate

See [industrial integration contract and launch guide](docs/INDUSTRIAL_API_INTEGRATION.md). The feature branch adds client API extensions, map-bound persistence, control lease and optional spatial gateway limits. These changes are not part of the earlier simulation-tested checkpoint; run fresh acceptance tests. Physical preview output remains disabled.

## Physical deployment hardening (simulation-first)

See [the hardening guide and release gates](docs/PHYSICAL_DEPLOYMENT_HARDENING.md). This branch introduces application-level fail-closed guards; no physical actuation is authorized. The supplied simulation console requires a simulation-clock API. Hardware commissioning and Docker acceptance remain separate gates.

## Unified Docker simulation candidate

See [simulation setup and validation](simulation/README.md). This adds an isolated simulation image and Compose file without changing the original hardware integration entry points. Import the actual simulation assets before building; runtime and cross-platform validation are pending.
