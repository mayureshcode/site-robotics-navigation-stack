# Commissioning v3 validation record

Branch `feat/pi5-hardware-commissioning-v3` builds on `feat/pi5-hardware-integration-v2` at `30d24a4e805b1864f0a48fd78154bc40c4361233`. This is an offline engineering assessment. No physical drive container was contacted and no movement was commanded on hardware.

## Requirements and evidence

| Senior's request | v2 behavior | v3 implementation | Remaining check |
|---|---|---|---|
| Start Docker without enabling the drive | Physical enable failed preflight and the gateway always used preview | Valid profiles load without live sensors. Legacy files start in preview. Pi health check reports dashboard and supervisor availability. | Actual Docker startup and stopped-sensor tests on ARM64 |
| Integrate the existing drive independently | Physical topic unreachable from this stack | Commissioning selects the protected Twist output. Raw wheel, drive, independent safety and cliff inputs remain separate. No vendor driver required. | Driver QoS, sign, units, update rates, independent stop and watchdog |
| Authorize manual commands | Browser limited to simulation operator or observer | Commissioning operator uses the existing private operator token, audit and exclusive lease. Reset and arm are separate. Disarm asserts stop. | Real stop times, loss of teleoperation, loss of network and process death |
| Protect navigation and diagnose faults | Simulation guard controls only | Health and gateway checks, map policy, authorization state, raw wheel status, publisher conflicts and odometry mode on the dashboard | Full ROS graph, TF timing, collision monitor and stopping distance |
| Configure without rebuilding | v2 host profiles and EKF already available | Mode and AUTO validation use the existing read-only host directory. Clock, drive route and ceilings remain protected. | Upgrade and rollback using a private site backup |
| Loop waypoints | Mission ended after last arrival | One pass, finite total or continuous, cycle counter, rechecked return leg, pause, resume and cancellation. No stored run state. | Real Nav2 goals including obstacles on the return leg |
| Keep the rest of the stack intact | GLIM, saved localization, EKF, footprint and calibration pipeline | Existing algorithms, environmental assets, model and calibration data retained. Simulation overlay applies. | Gazebo, real sensors and cross-platform acceptance |

## Executed

| Check | Result and boundary |
|---|---|
| Unmodified baseline | 156 passed on x86-64 Linux |
| Candidate offline suite | 206 passed, 0 failed. Includes the original 156 and 50 new cases. Run `bash scripts/verify_offline.sh` with the repository test dependencies. |
| Pi startup | Inert launch actions, synthetic calibration and temporary directories. Checked preview, commissioning, restart session isolation, invalid mode/clock/enable settings, separate AUTO approval and matching remaps. No ROS processes. |
| Gateway, arbiter and dashboard | Production callbacks with synthetic clocks, mocked ROS endpoints and temporary credential digests. Includes reset, arm, disarm, stale samples, denied inputs, source exclusion, duplicate publishers, timeout, replay, lease and observer restrictions. |
| Patrol | In-process state and action callbacks. Includes finite counts, continuous cycles, pause, resume, cancel and failed return checks. |
| Browser | Headless Chromium with real dashboard HTML, CSS and JS, mocked socket and telemetry, no 3D vendor scripts. Observed observer restriction, operator acquisition, confirmation, continuous selection, cycle counter and disarm request. |
| Simulation transport | Applied the existing overlay to a temporary install layout. Original and patched JavaScript passed Node syntax checks. All 3 simulation transition tests passed. No Gazebo physics or live WebSocket test. |
| Deployment | Three Compose files validated against the Compose JSON schema. Parsed both Dockerfiles. Shell syntax and ShellCheck warning-level checks passed for changed shell scripts. Configuration bundle generation checked. |

During development, a simulation mock exposed ambiguous truth testing of the new mode, and a new timing test used the decorator clock instead of the callback clock. Both were corrected and the suites rerun.

### Synthetic odometry regression

Ran the existing `tests/odometry/run_core.sh` harness against the available robot_localization sources with Eigen. The harness substitutes ROS timing utilities and uses generated measurements. These numbers are horizontal RMS error in metres. They do not test real GLIM, message delivery or drive accuracy.

| Scenario | GLIM proxy | Wheel | EKF |
|---|---:|---:|---:|
| Stationary | 0.0503 | 0.0013 | 0.0391 |
| Straight | 0.0503 | 0.0015 | 0.0391 |
| Slip | 0.0503 | 0.2308 | 0.0391 |
| Turn | 0.0503 | 0.0011 | 0.0391 |

Turn yaw RMS was 1.025° for the GLIM proxy, 13.237° for wheels and 0.863° for EKF. Wheel-only had the lowest horizontal error in three synthetic cases. Fusion reduced slip error and turn heading error in this fixture. Field accuracy remains unknown.

## ARM64 startup follow-up

The Mac ARM64 build at revision 738cc5d completed, but its isolated preview smoke
test stopped when the TF ownership check encountered DDS endpoint metadata with
an unknown node identity. The required odometry process exited and the launch
shut down before the dashboard probe could succeed. No handover archive was
exported. This is separate from the simulation mission command-timeout issue.

The startup guard now waits at most ten seconds for unresolved publisher
identities, withholding public odometry and TF until ownership is verified.
Known conflicting publishers are rejected immediately, as are unresolved
identities after initial readiness or the deadline. The dormant
robot_localization dynamic TF endpoint is isolated from the public Pi TF graph;
both EKF inputs already use odom/base_nav and publish_tf remains false.
The packaging smoke check now prints probe errors and complete container logs
on failure, without relaxing its checks.

Follow-up local verification: six direct Python checks passed (four discovery
topics, timeout and known conflicts, saved-map authority and invalid TF).
Modified Python files compile, package shell syntax and git diff checks pass.
The full pytest suite could not be rerun in the current environment because
pytest is unavailable. Repeat the ARM64 packaging smoke check on the Mac;
no physical drive or live ROS validation of this fix has been performed.

## Not executed and required before release

1. Build the v3 ARM64 image with `scripts/package_pi5.sh`. The script now starts both profiles on an isolated network, checks observer authentication and inhibited output and checks shutdown before export. Docker, Buildx, ROS 2, Gazebo and a Pi were unavailable here. No image archive or physical release has been produced.
2. Run the Windows, Linux and macOS simulation matrix with the actual Docker image. Exercise dashboard authentication, map save and reload, route closure, pause, cancel, disconnection, geofence and all dynamic obstacle zones. Confirm no physical output in simulation or preview.
3. On an isolated bench, verify measured transforms, footprint, brakes, traction, driver limits, clock sync, endpoint types, QoS and independent stop chain. With actuation isolated, record both EKF inputs, filtered output, /odom, TF ownership and command timing. Repeat with delays, dropouts, wrong frames and competing publishers. Test the external drive watchdog on gateway failure.
4. Validate latching and zero commands under sensor, operator, map, cliff, drive, collision, permission, network and power loss. Verify physical stop separately. Confirm no cached command or mission resumes after recovery or restart. Record Pi CPU, memory, latency, heat and throttling under load.
5. Complete measured manual trials and supervised single-pass acceptance under site controls before repeating patrols. AUTO configuration is an engineer's acknowledgement, not automatic validation. Leave it false pending the site review.

## Modified areas

- **Configuration and launch** — hardware_pi5.yaml, timing_config.py, topics.yaml, pi_config.py and navigation_preview.launch.py.
- **Control** — commissioning.py, common_nodes.py and command_arbiter.py. The private authorization channel uses a fresh per-launch key, a single-use gateway challenge and a short same-host time window. This does not secure the rest of the ROS domain.
- **Dashboard** — dashboard_node.py, ros_bridge.py, mission_manager.py and dashboard.js.
- **Deployment** — Dockerfile description, Pi compose.yaml, manage.sh, package_pi5.sh and run_industrial_preview.sh.
- **Handover** — root and Pi READMEs, PI5_V3_PLAN.md, PI5_V3_GUIDE.md, this report and tests/odometry/test_commissioning.py.

The package records the exact built commit in SOURCE_REVISION.txt. For an independent diff, run `git diff --stat 30d24a4 HEAD` on the v3 checkout.
