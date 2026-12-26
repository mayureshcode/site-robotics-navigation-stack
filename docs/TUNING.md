# Change a robot setting without rebuilding Docker

The first upgrade needs a new image because the launch code changed. After that, edit the files on the host and restart the service. The container reads them through a read-only directory mount. New tuning templates select `mode: ekf` by default for simulation and stationary integration evaluation. Use `mode: glim` for baseline regression testing. Existing Pi installations retain their host configuration: select `mode: ekf` in `config/tuning/odometry.yaml` if it still uses another mode. EKF requires both fresh odometry inputs; no physical navigation approval is implied. Physical drive remains disabled in all three modes.

## First change on the Pi

Complete the measured model and site setup in the Pi guide first. The installer prepares `config/` from `reference_config/`. Back up the entire private installation separately. Open a terminal in the handover folder.

```bash
bash manage.sh stop
cp -a config/nav2 "nav2-backup-$(date +%Y%m%d-%H%M%S)"
nano config/nav2/nav2.yaml
```

For a simple check, set `controller_server → ros__parameters → FollowPath → desired_linear_vel` from `0.2` to `0.15` m/s. Save the file, then run

```bash
bash manage.sh start
bash manage.sh status
docker compose logs --tail=100 navigation-preview
```

Look for `Validated tuning` and the selected odometry mode. A missing file, a duplicate key or a protected field should produce an error. An unhealthy preview can also mean a required sensor, safety input or lease is missing. Keep the robot stationary. After the controller has been configured, verify the value with this read-only check.

```bash
docker compose exec navigation-preview bash -c '
  source /opt/ros/jazzy/setup.bash
  source /opt/niihan/scripts/environment.sh
  source /opt/niihan/install/local_setup.bash
  ros2 param get /controller_server FollowPath.desired_linear_vel
  ros2 param get /lio_tf_filter mode
  ros2 topic info /odom --verbose'
```

A node that is still unconfigured may have no plugin parameters yet. Inspect the effective Nav2 file at the path printed in the launch log while the process is running. Never activate navigation just to check a parameter.

**Older Pi installation** — If `config/glim/config_ros.json` has an empty `glim_ros.extension_modules` list, change it to `["librviz_viewer.so"]`. Preserve the rest of your calibrated GLIM directory. Do not copy the simulation calibration over measured settings.

## Which file to edit

Pi v2 files are relative to the host's `config/` directory. The installer creates nested files from the repository defaults.

| Pi v2 file | Sole editable settings |
| --- | --- |
| `topics.yaml` | Raw, processed, GLIM, fusion, filtered, GNSS, battery and hardware feedback endpoints. Protected rows are checked against the command and safety contract |
| `ros_nodes.yaml` | Sensor frame rules, supervisor timeout, optional GNSS requirement, arbiter watchdog, conservative gateway caps, zone margin, timing diagnostics, map resolution, storage reserve and dashboard verification |
| `bringup/hardware_pi5.yaml` | Validated system clock, disabled actuation, scan policy and fixed watchdog limits |
| `nav2/nav2.yaml` | The five-section controller, planner, local and global costmap and velocity smoother overlay. A full copy of `nav2_dynamic_avoidance_jazzy.yaml` is also accepted if every protected field matches the shipped base. Only the overlay fields are imported. Prefer the shorter overlay |
| `tuning/odometry.yaml` and `tuning/ekf.yaml` | Mode and freshness gates, filter rate, input selection and covariance. Keep topic names in topics.yaml |
| `tuning/robot_params.yaml` and `tuning/sensor_params.yaml` | Measured footprint and scan projection heights |
| `robot/`, `glim/`, `site_identity.txt` | Trusted measured model, site calibration and identity. GLIM input topic fields in legacy JSON are inactive and reported at startup |

The Pi wrapper accepts identical duplicate arguments and rejects conflicting or reserved arguments. Pi v2 uses `pi_config_dir:=/config` and rejects competing launch overrides. To change the hardware clock profile or relax interlocks, a reviewed code change would be needed. Separate dashboard secrets stay in `config/security.json` with private token files outside the mount.

### Legacy and simulation layout

Paths below are relative to `src/niihan_slam/tuning` in the source checkout or the legacy tuning mount.

| File | What changes | How to tune |
| --- | --- | --- |
| `odometry.yaml` | Local source, raw and filtered topic names, timing gates | Choose `glim`, `wheel` or `ekf`. Use distinct absolute topics. The public output stays `/odom` |
| `ekf.yaml` | Update rate, prediction timeout, field lists, measurement and process variances | Start with 30 Hz. Choose a nonempty subset of `[x,y,yaw]` and `[vx,vyaw]` respectively. Use measured variances, in squared SI units |
| `nav2_params.yaml` | Controller speed, rotation, lookahead, Smac settings, inflation, costmap rates, velocity and acceleration bounds | Edit one value at a time. Vectors follow forward, lateral, yaw order. Keep lateral entries zero. Deceleration is negative |
| `robot_params.yaml` | Shared rectangular footprint for both costmaps | Enter signed rear, front, right and left extents in metres relative to the base. Current values reproduce the inherited simulation envelope |
| `sensor_params.yaml` | Scan height range, IMU and raw point-cloud input | Heights are in metres. An empty cloud topic inherits the launch argument. Keep the simulator's fixed IMU and wheel topics |
| `../glim/` on Pi | CPU GLIM sensor calibration and time corrections | Match the physical TF tree and manifest. Change the environment identity when the calibration or site changes |

For a wheel-slip experiment, increase the relevant wheel twist **variance** only when residual measurements justify it. Larger variance reduces trust in that measurement. Do not feed raw IMU to this EKF. If the encoder turn rate is unreliable, evaluate `wheel_fields: [vx]` against the same trajectory. Never use a ROS topic change alone to switch the navigation estimate.

## Other deployments

- For the generic preview, `compose.yaml` mounts the source templates at `/opt/tuning`. Set `NIIHAN_HOST_TUNING_DIR` to a different host directory if required. Keep `SITE_CONFIG_DIR` and `NIIHAN_DATA_DIR` as before. Run `docker compose up -d --force-recreate navigation-preview` after editing.
- For simulation, both Compose services mount the source templates at `/config/tuning`. Build the new image once with `docker compose -f compose.simulation.yaml build seaport`. Run one scene at a time. Use `docker compose -f compose.simulation.yaml up -d --force-recreate seaport` to reload. Replace `seaport` with `testyard` for the other scene.
- For an installed workspace, pass `tuning_dir:=/absolute/path` to the preview launcher or set `NIIHAN_TUNING_DIR`. Without either, it uses the installed templates. In the industrial wrapper, `nav2_config:=/config/tuning/experiment.yaml` selects a complete copy of the **five-section Nav2 overlay** in place of `nav2_params.yaml`. Unknown keys, plugin definitions and full unrestricted Nav2 files are rejected. Direct nonindustrial launches retain the previous full-file argument when no tuning directory is specified.

## What stays protected

Each layout requires its complete file set, even in baseline mode. Accepted keys and numeric ranges are in `niihan_slam/tuning.py`. The packed dynamic avoidance profile remains the industrial base. The host overlay adjusts engineering values within bounds. The footprint feeds both maps and local inflation scaling also feeds the controller. The existing timing profile sets simulation control, smoothing, expected planner rates, collision timing and optional GLIM CPU settings.

Launch controls the ROS clock, scan remap, behaviour tree paths, frame ownership, GLIM mapping switches, EKF planar mode, private channels and public output. It forces unknown-space planning off and retains wait-only industrial recovery, the collision command chain, dashboard authentication, lifecycle policy, geofencing, leases, stop rules, health checks and the disabled physical gateway. Smoother ceilings do not raise gateway limits. Tuning access does not confer permission to change safety policy.

## Rollback and diagnosis

1. Stop the service, restore the backup and restart. Set `mode: glim` to isolate fusion. If the old GLIM extension list was empty, correct it before restarting.
2. If `/odom` is missing, inspect raw topic rates and stamps, static `imu_link ← base_footprint` and `unitree_l2_link ← imu_link`, and the rejection reason in logs. EKF mode requires both fresh sources. A separate wheel driver must disable its odom TF broadcaster while retaining raw feedback.
3. If `/odom` exists but mapping is missing, inspect the private `/niihan/lio/tf` pair and mounting calibration. For a saved map, check site identity, checkpoint, initial pose and ICP status. See [validation](ODOMETRY_VALIDATION.md).
