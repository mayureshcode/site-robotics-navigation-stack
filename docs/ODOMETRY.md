# Odometry ownership and configuration audit

This review covers the navigation preview in `mayureshcode/site-robotics-navigation-stack` at `40326f170c805e1d92bd7a9d97dcf638890ce2aa`. The implementation lives on `feat/pi5-odometry-fusion-config`. Physical movement remains disabled. New templates select EKF for simulation and stationary integration evaluation. Retain GLIM for regression comparison; the [validation gates](ODOMETRY_VALIDATION.md) must pass before physical adoption.

## Before

```mermaid
flowchart TD
    L[LiDAR and IMU] --> G[GLIM]
    G -->|/glim_ros/odom| B[Map Bridge]
    L -->|gyro z| B
    B -->|/odom| N[Nav2 and health]
    G -->|private TF| F[TF filter]
    F --> T[odom to base_footprint and base_nav]
    F -->|mapping only| M[map to odom]
    S[Saved localizer] -->|saved mode only| M
    W[Raw wheel odometry] --> H[Health supervisor and motion gateway]
```

A topic switch alone left the GLIM TF in control of the local pose. The dashboard, local costmap, controller and safety checks could then observe incompatible estimates. The shipped navigation preview did not launch a wheel plus GLIM filter. Installing the package alone does not fuse anything.

## What the review found

| Location | Existing behaviour | Change or retained boundary |
| --- | --- | --- |
| `niihan_slam/niihan_slam/map_bridge.py` | Converted an IMU pose to the base, assumed aligned axes, used the latest gyro and ignored sensor lever-arm velocity | Tracks public odometry freshness. Projection, optimized clouds and checkpoint identity stay here |
| `tf_filter.py` | Relayed private GLIM TF and derived a planar sibling. Had no wheel or EKF path | One coordinator selects the estimate and publishes local TF and odometry |
| `saved_localizer.py` | Registers raw clouds against a site-bound checkpoint. Rejects weak fits | Keeps sole saved-mode global TF ownership. A bounded queue also handles TF arriving after the cloud |
| `navigation_preview.launch.py` and `niihan_navigation*.launch.py` | Set clocks, BT paths, scan, industrial behaviour, collision command chain, unknown-space policy and timing | Preserve those integration choices and merge validated tuning before the mandatory settings |
| `run_industrial_preview.sh` and Nav2 YAML | Fixed the entire three-zone profile and rejected custom files | Permit a strict overlay. Trusted plugin classes and command routing stay packaged |
| `common_nodes.py`, command arbiter and timing profiles | Sensor height defaults mixed with drive, freshness, lease, geofence, scan and stop constraints | Expose projection heights and raw input topics. Preserve gateway bounds, independent feedback, sensor freshness, collision zones, hardware restrictions and existing simulation-only timing path |
| `scripts/package_pi5.sh` | Emptied the GLIM extension list for smoke testing and then copied it into the handover | Retain the ROS output library, verify its presence and ship all tuning files |
| Docker and simulation | Already install Jazzy robot_localization. Simulator redirects encoder odometry and disables its external-stack TF bridge | Explicit ROS package dependency, read-only mounts, preflight and a read-only measurement tool |

CPU GLIM is pinned in `dependencies.repos`. The [publisher implementation](https://github.com/koide3/glim_ros2/blob/4d4ec524ccf1b02aa09b0af2af767ecc54343798/src/glim_ros/rviz_viewer.cpp) supplies uncorrected `odom → imu_link` pose, world-axis linear velocity and paired private TF. The reference CPU profile has covariance computation disabled. The old handover's empty extension list could leave ROS outputs absent even if GLIM started.

## After

```mermaid
flowchart TD
    L[LiDAR and IMU] --> G[GLIM]
    G -->|uncorrected odometry| A[Convert to base origin and axes]
    I[Timestamped gyro and calibrated static TF] --> A
    W[Wheel encoders] -->|raw wheel odometry| H[Health supervisor and motion gateway]
    W --> V[Validate wheel pose and body twist]
    A -->|glim mode| R[Odometry and TF coordinator]
    V -->|wheel mode| R
    A -->|local x y yaw| E[robot_localization EKF]
    V -->|forward speed and turn rate| E
    E -->|filtered estimate in ekf mode| R
    R -->|/odom| N[Nav2, dashboard, health and map status]
    R --> T[odom to base_nav and base_footprint]
    G -->|private TF pair| C[Time-aligned map correction]
    R -->|selected local pose history| C
    C -->|mapping only| M[map to odom]
    S[Saved map ICP localizer] -->|saved mode only| M
```

The diagram shows logical paths. Conversion, selection and correction share the existing `lio_tf_filter` executable. Only the selected path can write `/odom`. EKF is launched only in `ekf`. Raw encoder data always remains independently available to the hardened safety components.

## Implementation and rollout plan

1. Establish the GLIM profile as the regression reference and verify the two calibrated static sensor transforms. Stop any external driver publishing the same odometry or base TF. Leave its encoder topic active.
2. Compare wheel-only estimates under identical conditions. Wheel mode selects local odometry. Global mapping still needs GLIM. Saved-map registration uses the selected local base transform.
3. Enable the EKF in simulation. The coordinator publishes normalized `/niihan/fusion/glim` and `/niihan/fusion/wheel` measurements. The EKF returns `/odometry/filtered` with `publish_tf=false`. Nav2 uses the guarded `/odom` in every mode.
4. Repeat on held-out logs and the stationary target. Keep the baseline unless performance and safety gates pass.

### Measurements and time

The coordinator accepts monotonically increasing, nonzero ROS stamps inside the configured age and future windows. It matches gyro samples by sensor time after applying GLIM's time and angular scale corrections. The configured IMU frame is `imu_link`. The existing Gazebo IMU alias is accepted only with simulated time. GLIM and wheel data must use `odom`. Wheel pose must describe a planar base with child `base_footprint` or `base_nav`, at the same origin and with twist in child axes. The encoder driver must supply metres, radians, seconds and correct signs. Numeric validation cannot establish units or detect every incorrect physical calibration.

The full base pose is `T_odom_imu × T_imu_base`. Shift velocity by `ω × r` in odom axes before rotating into the yaw-only base. The static-only listener avoids any feedback through the coordinator's own outputs. The GLIM path checks the LiDAR-to-IMU transform against `T_lidar_imu` within 0.001 m per component and 0.001 per rotation matrix entry. Never substitute guessed mounts.

The filter uses two-dimensional local coordinates. Defaults select GLIM x, y, yaw and wheel forward speed and yaw rate. GLIM already uses the IMU, so neither raw IMU nor GLIM twist is fused a second time. Wheel position is integrated from the same encoders as wheel speed and is excluded. The diagonal variances in `ekf.yaml` are explicit post-conversion estimates, replacing upstream covariances. They need calibration. The EKF uses a two-second lag history for delayed measurements. The public gate withholds predictions once either source exceeds `max_age`. No mode changes automatically. An EKF prediction topic alone does not indicate readiness. Restart the stack after clock resets or changes of mode.

### TF and map identity

Only the coordinator publishes `odom → base_nav` (planar) and `odom → base_footprint` (full GLIM attitude and height in GLIM mode, GLIM residual tilt and height in EKF, planar in wheel). These are sibling frames. The description or hardware must supply calibrated base-to-sensor links only. Never add a second parent for a base frame.

Mapping joins the private GLIM global correction and full base pose at the same stamp. It computes

```text
T_map_selectedOdom(t) =
    T_map_glimOdom(t) × T_glimOdom_base(t) × inverse(T_selectedOdom_base(t))
```

The selected pose is interpolated between bracketing samples with shortest-arc rotation. Missing pairs and wide gaps yield no new correction. No extrapolation is used. GLIM's private offset is zero for this join. The configured TF forward offset is restored on public GLIM-mode transforms only. Saved mode disables GLIM mapping and isolates `lio_map`. Only accepted ICP fits can update `map → odom`. The map and localizer wait for matching TF with a 12-cloud queue capped at one second. Existing site identity, checkpoint checksum and initial-pose rules remain in force.

### Files for maintainers

- `src/niihan_slam/niihan_slam/` contains the coordinator, frame math, cloud queue, map consumers and configuration validation. `launch/`, `setup.py` and `package.xml` wire these into Jazzy.
- `src/niihan_slam/tuning/` contains the five host templates. See the [operator guide](TUNING.md).
- The two Dockerfiles, Compose files, Pi packaging, manager and preview scripts handle startup and installation.
- `tests/odometry/` covers configuration, construction of launch actions, routing, math and synthetic trajectories. `scripts/verify_offline.sh` includes the suite. `scripts/measure_odometry.py` measures a running system without publishing commands.
