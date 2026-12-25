# Odometry validation report

**Decision** — New tuning templates now select `ekf` for simulation and stationary integration evaluation; `glim` remains the regression baseline. The numerical test supports evaluation of `ekf`, not physical deployment. There is no approval for physical navigation. The numbers below come from generated measurements. No recorded robot data was available.

## Executed on x86-64 Linux

| Check | Result | Scope |
| --- | --- | --- |
| Base branch offline tests | 62 passed | Existing source and safety contracts |
| Updated offline suite | 115 passed | Original suite and 53 new cases, including the probe's numerical calculations |
| Launch matrix | 12 cases passed within the suite | Real configuration, temporary files, site identity, checkpoint verification, all three modes, both clock profiles and mapping or saved mode. Launch actions replaced by inert objects |
| Routing | Passed within the suite | Real coordinator callbacks and frame math with in-memory message and transport substitutes. Same-stamp pairing, yaw wrapping, reverse arrival, dropout, stale predictions, invalid quaternions, mounts, non-finite velocity, cloud expiry |
| Configuration | Passed within the suite | Matching original Nav2 defaults, custom files, remaps, plugin and safety overrides rejected, duplicate and missing keys, covariance shape and field masks |
| Existing regression checks | Passed within the suite | Grid and map persistence, dashboard API, no-go zones, deployment guard, spatial policy, timing, package and command contracts |
| Numerical comparison | 40 runs, 32,080 measurement updates | Upstream C++ EKF core and generated local measurements. No ROS execution or hardware |

Reproduce with Python 3.12, NumPy, SciPy, PyYAML and pytest. For the numerical test use g++, Eigen 3 headers and a [robot_localization source checkout](https://github.com/cra-ros-pkg/robot_localization/tree/fea7fc3dcad81c533121e4aa2fb1087a0565d8cc) at `fea7fc3dcad81c533121e4aa2fb1087a0565d8cc` from jazzy-devel. The installed binary version on the eventual target must be recorded separately.

```bash
bash scripts/verify_offline.sh
bash tests/odometry/run_core.sh /path/to/robot_localization
```

The runner compiles the upstream `ekf.cpp` and `filter_base.cpp` without editing them. It substitutes nanosecond time arithmetic, angle wrapping and disabled debug utilities for ROS dependencies. It feeds the configured measurement selection and variance vectors to `processMeasurement` with planar constraints. This isolates filter math from the ROS wrapper, TF, message queues, timer, prediction between callbacks and DDS.

### Matched-epoch simulation

Each scenario uses ten seeds, 20 seconds per seed and 201 comparisons per run. A GLIM-like local pose arrives at 10 Hz with independent Gaussian noise of 3.5 cm per horizontal axis and 0.018 rad yaw. Encoders provide 30 Hz forward and angular velocities with noise of 0.002 m/s and 0.001 rad/s. Wheel-only integrates those velocities. EKF gets the same velocities and local pose. Inputs are ordered, synchronous and free of simulated transport delay. The comparison does not run the GLIM front end or model real LiDAR drift, wheel skid dynamics or timing jitter.

| Scenario and metric | GLIM proxy | Wheel | EKF |
| --- | ---: | ---: | ---: |
| Stationary position RMS | 5.03 cm | 0.13 cm | 3.91 cm |
| Stationary mean final position error | 4.62 cm | 0.16 cm | 3.40 cm |
| Straight 4 m, position RMS | 5.03 cm | 0.15 cm | 3.91 cm |
| Straight 4 m, 10% encoder over-read, position RMS | 5.03 cm | 23.08 cm | 3.91 cm |
| Same slip run, mean final position error | 4.62 cm | 39.92 cm | 3.39 cm |
| Rotation at 0.25 rad/s, 8% turn-rate over-read, yaw RMS | 1.025° | 13.237° | 0.863° |

Repeating the same noise seeds makes the GLIM proxy's horizontal RMS identical across runs. The near-ideal wheel model wins the clean straight run. The filtered estimate reduces the effect of wheel bias in the slip and turn cases. Endpoint error includes random measurement noise. These short runs cannot establish long-term drift or physical accuracy.

C++ core time per measurement on this host was 12.8 µs median and 18.4 µs p95. The input rates above were generated. The shipped EKF timer is configured for 30 Hz. **Actual output frequency, sensor-to-output latency and Pi load remain unmeasured.** An EKF timestamp near the present can reflect prediction while source measurements are older.

## Running stack validation

Windows Docker simulation was subsequently exercised with `mode: ekf`. The operator's terminal output showed successful Nav2 lifecycle activation and `/local_ekf` subscriptions to `/niihan/fusion/glim` and `/niihan/fusion/wheel`, plus the `/odometry/filtered` publisher. This is startup and graph evidence, not a measurement of fusion accuracy or proof of accepted sensor samples. Existing physical restrictions remain unchanged.

### Remaining acceptance checks

The original offline test environment had no ROS 2 installation, Docker engine, Gazebo, Pi or live sensors. Neither image was built there. Launch tests do not establish real graph discovery, lifecycle activation, map accuracy or closed-loop navigation. Use the following acceptance plan before adoption.

1. Build both images once, verify the installed packages and GLIM output extension, and run the Pi package's stationary smoke check on an ARM64 build host. Keep the Pi gateway disabled. Confirm the dashboard reports missing sensors when disconnected.
2. On simulation, start one scene, verify raw topics, TF and mapping, then record stationary, straight, in-place rotation, turns, slip and stop segments. Record the same raw LiDAR, IMU, wheel, static TF, clock and independent ground truth for replay. Exclude previously generated public odometry and dynamic TF from replay. Use separate isolated ROS domains or sequential runs.
3. Run the original base revision and each of the three new modes against identical inputs. Verify initial alignment, frame signs, the ground truth reference point and clock. For each run record sample count, largest gap, RMS horizontal and yaw error, stationary drift, endpoint error and source ages. Compare the public estimate at common timestamps. Use the read-only probe below.
4. Inspect `ros2 topic info /odom --verbose`, `ros2 topic info /tf --verbose` and `ros2 run tf2_tools view_frames` where installed. Verify one public odometry publisher, one owner per local edge and only the expected global owner. Jazzy Python does not expose a publisher ID on each received TF message. The probe checks graph names, frame parents and duplicate or reversed stamps. Confirm exact TF authority by tracing publishers separately.
5. Delay and withhold wheel, GLIM and IMU inputs independently during isolated simulation. Verify stale EKF output never propagates as fresh public odometry. Check hardened health, lease expiry, stationary checks, stale-command stop, geofence rejection and emergency stop. Confirm there is no uncommanded mode switch.
6. Save a verified checkpoint, restart with the same site identity and `mode:=localization` or `auto`, supply initial pose and verify ICP acceptance, rejection and recovery. Check the GLIM private map frame stays isolated. Repeat with an incorrect identity to confirm rejection. The standard simulation script explicitly selects mapping, so use the preview launch with the simulated I/O and matching checkpoint for the saved-mode run.
7. In simulation, compare Nav2 goal completion, path tracking, slowdown, caution, stop and clearance, dashboard mission pause/resume, waypoint arrival, geofence and collision response against the baseline. Check the command path through the arbiter and gateway. No hardware motion is needed for these tests.
8. Measure Pi CPU, memory, temperature, throttling, transform age, DDS delay and missed deadlines during stationary sensor replay. Compare each mode at equal sensor rates and load. Agree on acceptable limits with the commissioning engineer before enabling any further integration.

### Read-only rate and accuracy probe

After simulated localization stabilizes, run the command from the repository root. The probe listens to an already running scene and never publishes drive commands.

```bash
docker compose -f compose.simulation.yaml exec seaport bash -c '
  source /opt/ros/jazzy/setup.bash
  source /opt/niihan/scripts/environment.sh
  source /opt/niihan/install/local_setup.bash
  python3 /opt/niihan/scripts/measure_odometry.py --seconds 60 --truth /niihan/ground_truth --ros-args -p use_sim_time:=true'
```

Use `--saved` for the saved localizer. For the original revision, run the new probe from a separately sourced checkout on the same graph with `--baseline` to expect the original `slam_map_bridge` publisher. For stationary Pi tests omit truth and simulated time. The probe reports ROS receipt age, interpolates ground truth and compares trajectories relative to their first shared sample. A full acceptance run must also inspect absolute map alignment. Collect source-to-output latency from timestamped input and output traces. Record `docker stats --no-stream` and the Pi's thermal and throttling status separately.

## Outstanding hardware inputs

The robot model is undecided. Obtain measured footprint with overhang, wheel radius and track, skid-steer calibration, encoder resolution and signs, IMU and LiDAR mounting transforms, clock offsets, sample rates and variances under load. Verify drive health, watchdog, emergency stop, independent braking, obstacle clearances and floor hazards with the hardware team. Review site identity and map compatibility after calibration. No physical URDF, sensor offsets or wheel dimensions were finalized.
