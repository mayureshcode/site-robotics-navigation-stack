# Pi 5 integration v2 validation record

26 December 2026 · x86-64 Linux · ROS 2 Jazzy target · source baseline `1922271`

**Disposition** — Ready for review and an isolated ARM64 build. Physical drive remains disabled. No motor, safety controller, measured robot model, ROS bag, live ROS graph, Gazebo or Pi was used.

## Results

| Check | Outcome | Evidence and limits |
|---|---|---|
| Existing offline suite | 115 passed before changes | Baseline regression reference |
| Current offline suite | 156 passed, zero skipped, zero failed | Ran `bash scripts/verify_offline.sh` with Python 3.12, NumPy, SciPy, PyYAML, pytest and Xacro 2.2.0. The first expanded run had seven test harness errors because it treated a launch action as an argument. Corrected and reran |
| Launch and reconfiguration | Passed offline | Six Pi combinations cover three modes and mapping versus a verified saved checkpoint. Each constructs the launch twice with different host velocities. Twelve existing combinations also exercise simulation and legacy hardware settings. Launch actions and ROS CLI are stand-ins |
| Host configuration | Passed offline | Generated nested templates. Exercised fresh installation, idempotent reinstallation, v1 backup and migration, conflicting files, missing and duplicate keys, bad types, remaps, speed bounds, timing, unverified site refusal, five-section overlay and guarded full profile |
| Model and TF | Passed offline | Real Xacro expansion, raw URDF, malformed and placeholder models, invalid topology, fixed parents, relative calibration, duplicate endpoint and broadcaster logic. Synthetic inputs only. DDS discovery remains untested |
| Interlocks and mapping | Passed offline | Existing timing, stale sensor, covariance, validity and dropout tests, synthetic checkpoint and map identity, API permissions, policy, geofence and latch tests. No physical stop or obstacle avoidance test |
| Entrypoint and shutdown | Passed offline | Shell checks, stubbed ROS setup and CLI, identical and conflicting flags, simulation arguments, deferred file deletion test. Actual GLIM startup and draining remain open |
| Static deployment checks | Passed | Compose specification schema validation for Pi, generic and simulation deployment. Dockerfile parser for both images. Bash syntax, ShellCheck warning level on changed scripts, Python compilation and dashboard JavaScript syntax |
| Image build, Docker export, physical-clock smoke, Gazebo | Unexecuted | No Docker runtime, ROS 2, colcon or Gazebo in the test environment. Image build and live service acceptance are pending |
| Pi performance, real odometry and motion | Hardware required | No ARM64 execution, sensor playback, live frequency, end-to-end latency, CPU, temperature, memory, stopping distance or physical navigation measurements |

## Synthetic comparison

Recompiled the upstream `robot_localization` C++ filter core with the repository's ROS time and logging substitutes. Forty generated runs covered 32,080 updates. The 20-second scenarios used ten seeds each. The first two columns after the scenario describe separate input estimates. The final column is the EKF output.

| Metric | GLIM-like input | Wheel only | EKF |
|---|---:|---:|---:|
| Stationary XY RMS, m | 0.0503 | 0.0013 | 0.0391 |
| Straight XY RMS, m | 0.0503 | 0.0015 | 0.0391 |
| Slip XY RMS, m | 0.0503 | 0.2308 | 0.0391 |
| Slip mean final position error, m | 0.0462 | 0.3992 | 0.0339 |
| Turn yaw RMS, degrees | 1.025 | 13.237 | 0.863 |

In this model wheel-only had the lowest straight error, while fusion handled the injected slip and turn bias better. The measured median and p95 filter computation times were 8.42 and 16.19 microseconds on this host. These are single measurement updates. Synchronous 10 Hz pose and 30 Hz wheel inputs are generated. They do not establish real sensor rates, transport latency or performance on a Pi. See ODOMETRY_VALIDATION.md for the full methodology.

Reproduce from the checked-out branch with g++, Eigen and the upstream [Jazzy source](https://github.com/cra-ros-pkg/robot_localization/tree/fea7fc3dcad81c533121e4aa2fb1087a0565d8cc).

```bash
bash scripts/verify_offline.sh
bash tests/odometry/run_core.sh /path/to/robot_localization
```

## Acceptance evidence still needed

1. Run the ARM64 packaging script. Save the revision, image architecture, package versions, isolated HTTP and WebSocket result, RSP and EKF discovery and clean shutdown logs. Confirm no smoke calibration or credentials entered the bundle. Repeat the startup and stop cycle.
2. In isolated Gazebo testyard and seaport sessions, verify map save and reload, initial pose correction, fresh filtered odometry, zero conflicting TF parents, Nav2 lifecycle, successful waypoint patrol and obstacle avoidance. Exercise E-stop, permission loss, stale commands, lease expiry, geofence and map mismatch. Keep the independent safety chain in place.
3. Have the hardware team measure the full footprint, body, wheel radius, track width, encoder scale, sensor axes and transforms. Verify sensor timestamps, synchronization, wheel twist in child axes, left/right conventions, covariances and LiDAR point timing. Confirm that the calibrated robot fits the collision monitor zones and operating margins.
4. With motors isolated, verify the external interfaces below and record rates, latency and dropouts. Replay the same recorded trajectory with independent ground truth through each mode. Compare stationary drift, straight distance, yaw, motion during slip and stale-input behavior. Verify EKF uses GLIM pose and wheel twist, no second raw IMU update and exactly one filtered source. Measure Pi resource headroom under load.
5. Commission the actual driver, genuine permissions, hardware E-stop and verified stopping performance through a separate review. This branch provides no path to enable physical actuation. Do not fabricate missing feedback.

| Default topic | Message | Responsible party |
|---|---|---|
| /niihan/raw/lidar/points | sensor_msgs/PointCloud2 | External LiDAR in unitree_l2_link |
| /niihan/imu/data | sensor_msgs/Imu | External IMU in imu_link |
| /niihan/wheel/odom | nav_msgs/Odometry | External encoder driver, odom to base_nav or base_footprint, no public TF |
| /niihan/drive/healthy | std_msgs/Bool | Actual drive diagnostics |
| /niihan/safety/drive_permitted | std_msgs/Bool | Independent safety system |
| /cliff/status | std_msgs/String | Actual cliff monitor, SAFE only when genuinely clear |
| /cliff_scan | sensor_msgs/LaserScan | External cliff observation for configured costmaps |
| /niihan/drive/cmd_vel | geometry_msgs/Twist | Intended physical driver interface. No preview publisher here |
| /niihan/preview/drive/cmd_vel | geometry_msgs/Twist | Disabled preview gateway only. Never connect an actuator |
