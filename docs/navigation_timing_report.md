# Navigation timing and stop investigation

**19 December 2026 · Integration candidate · Motion release pending**

Reference revision `95b1be67e0a07782c9aec46d27b20fde10392f20` on
`feat/unified-cross-platform-docker`. Scope covers the Jazzy preview, Testyard,
the shared motion gateway and the observer-only Pi 5 deployment. Earlier incident
logs came from a Windows Testyard run. The Windows checkout showed `357e49b`.
The exact image associated with each incident is unknown.

## What failed

| Issue | Evidence | What the candidate changes and what remains open |
|---|---|---|
| A. Protected command gap | A 20 Hz controller missed a cycle about 10 ms before the gateway reported command age 251 ms and tick gap 20 ms. The recorded age is the watchdog observation. The next command arrival is unknown. | Publish the drive output, including zero, before serializing guard status. Compare DDS source times, observer receipt and actual gateway callbacks. The first slow stage is still unknown. |
| B. Transform availability | Two Collision Monitor lookups asked for times 15 ms and 2 ms ahead of the latest odometry transform. The first occurred roughly 352 s after A. These are stamp offsets, not full TF latency measurements. | The relay explicitly uses simulation time. An opt-in simulation path levels clouds at measurement time with bounded nonblocking retries. Collision Monitor still needs the current base transform, so scan synchronization alone may not resolve these errors. Keep the existing 200 ms tolerance. |
| C. Localization | The dashboard reported a stale or unavailable pose about 23 s before A. No synchronized GLIM, odometry and TF trace exists for that stop. | Separate display of missing TF, invalid or frozen pose, and delayed but valid pose. Compare stamp age to ROS time, wall delivery gaps and callback durations before changing GLIM load. |
| D. Interlock | A later snapshot had E-stop asserted, control denied and intent false. The topic queries were sequential. These states can be consequences of a stop. | Capture the first observed failed check, timestamp, measured age and limit in the latch. Show the current blocker separately. Explicit recovery remains mandatory. |

The original gate invalidates the cached command on a failed lease or spatial check.
With continuing motion intent this can produce `protected_command_timeout` even
when a command arrived recently. The generic reason is retained for compatibility.
The diagnostic field `first_fault.prerequisite` identifies the failed check.
When multiple checks fail within a single tick, this is evaluation order, not
proof of the earliest physical event. Missing samples and non-temporal gates have
null age or limit. Unix time is for correlation, monotonic time for intervals,
and ROS time for TF age. The record lasts until successful reset within a process.
A restart begins latched at startup. Preserve logs before restarting.

`intent_age_s=4.526` was elapsed time in the same intent state. A distinct
timestamp updates with every heartbeat. Timeout logs now distinguish
`intent_duration_s` and `intent_heartbeat_age_s`. The existing simulation overlay
still waits for an accepted goal handle and excludes pause, cancel, arrival,
capture and obstacle hold. It does not invent heartbeats during transitions.

A Docker CPU snapshot of 1238% is about 12.4 logical CPUs, out of 28 reported.
It does not measure scheduling delays. Neither CPU saturation, a blocked path,
an internet outage nor GLIM alone is established as the cause.

## Results and release gates

| Measurement | Original | Candidate |
|---|---:|---:|
| Offline deterministic gateway fault cases producing zero output | 8/8 | 8/8 |
| Cases with a structured, correct first prerequisite in that replay | 0/8 | 8/8 with diagnostics |
| Healthy replay requested and emitted linear speed | 0.10 m/s | 0.10 m/s |
| Official 600 s Testyard comparison and five goals completed | Pending | Pending |
| Protected timeouts / Collision Monitor extrapolations / stale stops / interlock latches during the comparison | Unmeasured | Unmeasured |
| Active safe command p95 / max / margin to 250 ms | Unmeasured | Unmeasured |
| GLIM processing plus transport age, TF rate and latency | Unmeasured | Unmeasured |
| Physical braking distance and stopping time | Unmeasured | Unmeasured |

The supplied logs contain at least one protected timeout, two extrapolation
errors, one stale-localization stop and one interlock snapshot. These excerpts
have no common observation window. Prior screenshots showed missions ending
after 2 of 3 and 1 of 4 waypoints. None constitutes the reference benchmark.

The controlled replay ran the original and candidate gateway tick and latch with
mocked ROS endpoints, a 10 s monotonic clock, intent since 9 s and a last good
command at 9.99 s. Inject one fault at a time. Set the command arrival to 9.749 s,
remove TF, or age one of wheel, health, lease, intent, policy and map receipts to
3.1 s. Both implementations stopped on the first evaluated tick in all eight cases.
TF, lease, policy and map loss all produced the generic command timeout in this
fixture. The structured detail identified each separately. This tests logic only.

The workspace lacked Docker, a Docker socket, ROS 2, Gazebo and a Pi. The reference
attempt ended before recording because the Docker executable was missing.
No live per-commit replays, image builds, under-load comparisons or braking tests
were possible. The release gate stays open. The thresholds must remain unchanged
until validated. Require zero unexpected events of all four types, completion of
all five goals, p95 near 50 ms, a comfortable positive maximum-interval margin,
all stop injections passing and stable control and camera streams.

### Executed checks

- Original offline suite 35 passed. Candidate `bash scripts/verify_offline.sh` 62 passed.
- `python3 docker/simulation/test_sim_transitions.py` 2 passed. Compares the installed simulation patch with shared logic and tests goal acceptance.
- `python3 docker/simulation/test_dashboard_overlay.py` 3 passed including JavaScript confirmation regressions.
- `python3 docker/simulation/test_timing_report.py` 2 passed. Tests route validation, idle exclusion, missing data and log counts.
- `python3 docker/simulation/check_dashboard_streams.py` passed using Chromium, real loopback WebSockets and a mocked ROS node. Covered authentication, preview loss, control renewal, slow acknowledgement, release, explicit disconnect and stalled telemetry.
- Python compilation, shell syntax and YAML parsing passed. Docker Compose runtime validation remains pending.

## Phase 0 source audit

The following rates are configured or event-driven. Measure actual delivery
with the observer. QoS R10 means reliable volatile depth 10. Sensor means the
ROS sensor-data profile. External endpoint details need runtime confirmation.

| Publisher and output | Configured cadence and QoS | Execution |
|---|---|---|
| Gazebo bridge, relay to `/niihan/raw/lidar/points` and IMU | Sensor-driven, relay sensor QoS | External bridge and separate Python relay, sensor stamps preserved |
| GLIM odometry and `/niihan/lio/tf` | LiDAR-driven, sensor inputs, IMU depth 1000 | GLIM process, CPU backend, configured 2 preprocessing and 2 odometry threads |
| `lio_tf_filter` to `/tf` | Coherent stamps, reliable depth 100 | Python, one spin loop. Mapping requires matching global and base transforms |
| `slam_map_bridge` to `/odom`, `/map`, `/niihan/slam/status` | Odom on input R10, map 1 Hz transient local depth 1, status 1 Hz R10 | Python, one spin loop, ROS timer |
| `sensor_adapter` to `/niihan/navigation/scan` | Per accepted cloud, sensor QoS | Python with TF listener. Measurement stamp retained |
| Controller and recovery to `/cmd_vel_nav`, velocity smoother to `/cmd_vel_smoothed` | Target 20 Hz each, unstamped Twist | Separate Nav2 processes. Check live endpoint QoS and executor settings |
| `command_arbiter` to `/niihan/cmd_vel/selected` | On input plus 10 Hz steady reevaluation, R10 | Python. Cached input can repeat for 500 ms, so fresh downstream output alone cannot prove fresh controller input |
| `collision_monitor` to `/niihan/cmd_vel/safe` | On selected input, final protected Twist | Separate Nav2 process. Base frame `base_nav`, odometry frame `odom` |
| `health_supervisor` to `/niihan/motion_permitted` | 10 Hz steady, R10 | Python, sensor subscriptions |
| Secured dashboard to lease, intent and policy | 10 Hz nominal wall timer, R10. E-stop transient local | ROS thread, state lock shared with asyncio server and separate HTTP service |
| Simulation gateway to `/niihan/simulation/drive/cmd_vel` and private guard status | Safe input R10, output 50 Hz steady, status up to 10 Hz R10 | Separate Python node. Preview gateway remains disabled |
| Gazebo adapter | 20 Hz steady, independent 250 ms command expiry | Separate process, explicit clock advancement and wheel checks |

Project Python nodes normally use `rclpy.spin` with the default mutually exclusive
group for ordinary subscriptions and timers. TF listeners can use a separate
reentrant group. No change to executor concurrency or command QoS was justified
by the supplied data. In particular, changing every subscription to depth one
could lose a short stop or permit transition.

`navigation_preview.launch.py` propagates the selected clock to GLIM, filter,
map bridge, sensor adapter, arbiter, supervisor, gateway, saved localizer and
dashboard. It rewrites Nav2 parameters and forwards through `niihan_navigation`
to `niihan_navigation_core`, including the lifecycle manager. The industrial
launcher selects `nav2_dynamic_avoidance_jazzy.yaml`. Gazebo supplies `/clock`,
seed 42, and external stack mode. The enabled simulation gateway explicitly
uses ROS simulation time. The relay previously inherited the system clock but
copies stamps unchanged. No evidence links that default to a stop. The Gazebo
adapter consumes the clock directly. Watchdogs deliberately use steady time.
The Pi Compose file explicitly sets `use_sim_time:=false`. A paused simulation
must never freeze stopping protection.

### Timing inventory for the audited Python paths

All values in seconds unless noted. These are source defaults. Keep independent
gates separate even when their current numeric values coincide.

| File | Timers, ages and deadlines |
|---|---|
| `common_nodes.py`, `contracts.py` | Sensor warning throttle 5, scan metadata 0.1, supervisor tick 0.1, sensor timeout 1, future allowance 0.05, external safety 0.3. Gateway tick 0.02, report 0.1, intent transition grace 0.5, TF future allowance 0.1. Command 0.25, health 0.3, lease, heartbeat, wheel, policy and TF 0.5, map identity 3. Opt-in scan retry tick 0.01, queue bound 4, dwell below 0.2 |
| `deployment_guard.py`, `command_arbiter.py` | Sample future allowance 0.05, acceleration integration cap 0.05, arbiter tick 0.1 and source timeout 0.5 |
| `map_bridge.py`, `saved_localizer.py`, `navigation_preview.launch.py` | Map/status 1, odom freshness 2, autosave 60 or disabled for industrial, saved-map publish 1 and cloud interval 0.4, arrival dwell 1 |
| `ros_bridge.py` | Pose age 1, future 0.1, frozen 3, safety 0.05, history 1, lifecycle poll 1, pending 2, received 3. Wheel 0.75 and reset 0.5. Point display throttle 0.2, guard 0.5, grid match 2, map and SLAM 3, saved localizer 1.5, health 2, API lease 0.5. Arrival dwell 1, deadline 10, image age 1, capture deadline 8. Obstacle hold 60, clear dwell 1, validation ceiling 300 |
| `ros_bridge.py` auxiliary inputs | RTK receipt 2 simulation or 0.5 hardware, stamp window −0.05 to 0.5, GNSS 1, alignment 3, battery 5 with 0.1 future allowance, camera connected 2, camera fresh 1 |
| `safety_manager.py`, `dashboard_node.py`, `industrial_api.py`, `create_api_credentials.py` | Manual command 0.3, lease publication and legacy stream 0.1, lease default 3, SQLite wait 1, reset deadline 0.8 and poll 0.02, authentication 5, ping and response 10 each |
| `simulation_streams.py`, `sensor_relay.py`, `seaport.py` | Control 0.1, preview 0.5, relay warning throttle 5, adapter tick 0.05, command 0.25, advancing clock and wheel 0.5, wheel future 0.1 |
| `timing.py` | Optional callback warning above 0.02, input gap above 0.1, aggregate every 10 or 1000 samples. Display-only delayed marker above half the existing pose age limit |

The inventory covers the navigation and simulation paths inspected on the
reference branch and additions here. External binaries, firmware and unrelated
utilities were outside this source audit. The GLIM config has a 0.1 s TF offset.
Measure actual TF stamps before changing it.

## Configuration and recovery

`src/niihan_bringup/config/` installs with the package. Launch arguments
`timing_config_dir:=/absolute/path` and `timing_diagnostics:=true` select a
directory and enable diagnostics. Without overrides the installed directory is
used and diagnostics are off. Restart to load changes. Use the same read-only
directory for both gateways. Never edit mounted files during startup.

- `simulation.yaml` selects the optional `sync_scan_tf` experiment. Off by default. It queues at most four clouds, uses the newest transformable stamp and drops expired data. No substitution with latest TF. Check for scan starvation and clock resets before enabling beyond a trial.
- `safety_limits.yaml` accepts a bounded simulation value between the fixed minimum and maximum for each input. Python independently verifies those bounds. The ceiling always equals the original value.
- `hardware_pi5.yaml` locks every original gateway limit and disables output. The hardware path ignores simulation tuning. No physical driver is commissioned.
- `navigation.yaml` sets simulation controller and smoother rates together, expected planner rate and Collision Monitor tolerance. Defaults remain 20, 20, 2 Hz and 0.2 s. Source timeout 1 and stop publication timeout 2 remain unchanged.
- `localization.yaml` retains the 1 s pose limit. GLIM override defaults off. With explicit opt-in only the temporary simulation copy is modified. Test voxel size and thread counts separately against pose accuracy, thin obstacles and CPU load. No new default downsampling.
- `docker/simulation/compose.low-contention.yaml` is an existing optional experiment with software rendering threads 4, OpenBLAS and MKL 1, OpenMP 2 and passive waits. No speculative CPU affinity, real-time priorities or hardware limit changes.

For a fault, stop the mission, preserve logs and inspect the first failure.
Check the current blocker and resolve it. Reauthenticate and reacquire control
if necessary. Verify current map identity, pose, operating boundary, command
intent idle, fresh stationary wheels and a clear path. Use the authenticated
operator controls to clear the software stop only when appropriate, then
request **Reset simulation guard**. A failed reset must leave motion inhibited.
A successful reset still requires a new command after the reset epoch.
Never automate a reset or repeat the last command to hide input loss.

## Reproducing the comparison

Use one dedicated Testyard at a time with a fresh simulation session and the
same Docker resources. Preserve all existing volumes and use separate project
names for the two trials. Save results outside the repository. The collector
requires Python 3.10+ on the host. On Windows use PowerShell and replace
`python3` with `py -3` if needed.

Create a reference checkout from the candidate repository root.

```sh
git worktree add --detach ../timing-reference 95b1be67e0a07782c9aec46d27b20fde10392f20
```

Run these commands **in the reference checkout** after setting the Compose
project environment. In PowerShell use `$env:COMPOSE_PROJECT_NAME="timing-reference"`.
On macOS or Linux use `export COMPOSE_PROJECT_NAME=timing-reference`.

```sh
docker compose -f compose.simulation.yaml build testyard
docker compose -f compose.simulation.yaml up -d --no-build testyard
docker compose -f compose.simulation.yaml ps -a
docker compose -f compose.simulation.yaml exec -T testyard bash /opt/site-sim/scripts/check.sh
```

Wait for healthy streams. On a fresh run with unconfigured nodes, activate once
and verify the lifecycle states.

```sh
docker compose -f compose.simulation.yaml exec -T testyard bash /opt/site-sim/scripts/activate_nav2.sh
docker compose -f compose.simulation.yaml exec -T testyard bash /opt/site-sim/scripts/check.sh
```

Check clocks and actual publisher/subscriber QoS in the running container.
Run before recording to avoid loading the benchmark.

```sh
docker compose -f compose.simulation.yaml exec -T testyard bash -c '
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
for n in $(ros2 node list | sort -u)
do
    echo "$n"
    timeout 5s ros2 param get "$n" use_sim_time
done
for t in /clock /tf /cmd_vel_nav /cmd_vel_smoothed /niihan/cmd_vel/selected /niihan/cmd_vel/safe /niihan/navigation/scan /glim_ros/odom
do
    ros2 topic info "$t" -v
done
ros2 param get /collision_monitor transform_tolerance
'
```

1. Open the local dashboard at http://localhost:8080. Use private test credentials. Rotate any credentials previously pasted into messages before sharing the deployment. Disable camera and 3D for both initial trials. Verify Nav2, current pose, live map, obstacle visibility and free space along the entire route.
2. With exclusive simulation control, review the boundary, approve the map, and **write** the five map-frame points in order. Use X values 1, 2, 3, 2, 1 m. Each Y is 0 and each Z is −0.48 m, with no yaw override. This route assumes the observed Testyard elevation. Abort if the actual site, elevation, geofence or path makes it inappropriate. Confirm idle, clear and stationary before intentionally resetting the guard. Select Auto. Leave the mission READY.
3. From the reference checkout, run the candidate collector using its **absolute path**. In the command below replace `/path/to/candidate` with the candidate checkout. The script uses only observer authentication, reads the route and sends no motion, reset or lease commands. Start the mission manually on its verification prompt. Keep the dashboard foreground. Supervise for the entire 600 s. If motion fails, retain the latch and allow observation to continue when safe. A session disconnect or unverified route invalidates the recording.

```sh
python3 /path/to/candidate/docker/simulation/timing_scenario.py --diagnostics ../baseline-run
python3 /path/to/candidate/docker/simulation/analyze_timing.py ../baseline-run
```

4. Verify a complete recording, preserve the result directory, end the simulation safely and stop the reference service with `docker compose -f compose.simulation.yaml stop testyard`. Return to the candidate checkout. Change the Compose project to `timing-candidate` using the same environment variable. Rebuild because both installed Python code and the image overlay changed.

```sh
docker compose -f compose.simulation.yaml build testyard
docker compose -f compose.simulation.yaml -f docker/simulation/compose.timing.yaml up -d --no-build testyard
```

5. Repeat the health, lifecycle, clock, QoS and operator steps identically. The second Compose file mounts the timing directory read-only and enables diagnostics. Run the collector from the candidate root.

```sh
python3 docker/simulation/timing_scenario.py --diagnostics ../candidate-run
python3 docker/simulation/analyze_timing.py ../candidate-run
```

6. Repeat without the timing overlay to quantify instrumentation overhead. Repeat separately on each platform and at each candidate revision being evaluated. Use distinct run directories. Change only one factor at a time. Test the low-contention Compose override, then scan synchronization, then any GLIM experiment only if supported by measured age or CPU evidence. Recreate the test session for each, without deleting data. Record revision, image ID, platform, resource caps, world, seed, ROS parameters, CPU/memory use and dashboard settings.

### Reading the evidence

- Check `recording_complete`, `route_completed`, `missing`, latches and logs together. The measured window is 600 wall seconds. The mission may finish earlier. `observed_intent_s` separates active time from idle time. A short completed route does not establish ten minutes of continuous driving. Repeat under sustained operator-supervised load before claiming endurance.
- `seconds` reports min, mean, nearest-rank p95 and max in seconds. `*.dds` uses positive increments between middleware source timestamps where available. `*.receive` uses monotonic observer callback time. `*.active_receive` excludes intervals crossing intent changes. `safe.active_receive` is an observer measurement. Check the enabled simulation gateway's own `gateway_input_s` reports and `gateway_input gap_s` warnings too. A terminal loss may have no next sample. Inspect the latch, not just the interval histogram. The 250 ms margin is 0.25 minus the largest observed active safe interval.
- The observer is best effort and can drop samples. A controller topic also carries recovery commands. DDS time is a publication proxy, not a publisher-internal trace. A GLIM header age includes processing, transport and scheduling. TF age may be negative due to configured offsets. `odom>base_link` is collected if published. The active stack uses `odom>base_nav` and `odom>base_footprint`. Compare newest TF stamps with the scan stamp and the requested current base time independently.
- A gap starting at controller output suggests controller scheduling or upstream data. A regular smoother and selected stream followed by safe output loss points to Collision Monitor or its inputs. Regular safe publication with delayed gateway callbacks points toward delivery or executor contention. An arbiter heartbeat can hide missing upstream updates. Never treat zero output as evidence of an obstacle without zone or scan evidence.
- Check raw Docker timestamps around every incident. The analyzer counts the original timeout log and observed latch transitions separately to avoid double counting. A telemetry loss, missing source timestamps, rotated log, skipped mission state or unobserved input requires review. No automatic release pass is issued.

### Live fault injection still required

Use an isolated simulation with no hardware bridge. One fault per fresh, supervised trial. Record last good receipt, first inhibit, first zero drive command, last nonzero wheel sample, standstill, reason and reset attempt. Interrupt protected output, wheel odometry, map TF, localization and each authorization source separately. Check expired inputs inhibit motion, the independent Gazebo stop works if the gateway itself stalls, restored inputs alone do not restart motion and a reset cannot replay the previous command. Verify E-stop, genuine obstacle stops and boundary rejection independently. Stop the trial on any unexpected motion.

## Raspberry Pi 5 validation checklist

- [ ] Build and identify the ARM64 image with the root Dockerfile. Use the Pi Compose profile, real clocks and calibrated extrinsics. Keep physical outputs isolated and the preview driver disabled.
- [ ] Verify sensor stamp synchronization, monotonic advance, QoS, TF ownership, frames and end-to-end latency with real LiDAR, IMU and wheel data. Validate clock loss and out-of-order samples.
- [ ] Record sustained GLIM load, temperature, clock throttling, memory, scheduling delay and processing age under realistic sensor and dashboard load.
- [ ] Measure controller, smoother, selected, protected and gateway intervals separately. Record p95, p99, worst gap and margins along with TF age, localization health and interlock history.
- [ ] Verify independent hardware E-stop, motor-controller watchdog and fail-safe loss of power, communication and authorization on an approved isolated bench. Verify deliberate rearming and no command replay.
- [ ] Before any separate actuation approval, have the responsible hardware team establish stopping time and distance versus speed, payload, surface and slope including detection latency, actuator delay, braking and uncertainty. Review clearances against worst case, with documented sign-off.
- [ ] Repeat supervised mission, obstacle, localization-loss and fault tests on approved hardware. Archive results and obtain an independent safety review before any limit change or field release.

## Update for the senior reviewer

I reproduced a reporting issue in the motion gateway. A missing transform or expired permission could appear as a command timeout. The new diagnostics preserve the first failed check, and all eight injected gateway faults still produced zero output offline. I also added a repeatable Testyard test and an optional scan synchronization trial. Safety deadlines are unchanged. The code is ready for integration review. Continuous navigation and Pi 5 operation still need live validation.
