# Navigation integration preview — handover notes (2026-12-11)

**Status: engineering integration preview; not approved for physical autonomous operation.** No formal release tag or commissioning approval is implied.

## Configuration baseline
- Tested source checkpoint: `c2052c1e8c29e1e9236a791fce12729670a9f98c`.
- Regression baseline: `main`, commit `202757d86d263d4681c9ef17f2cf0d2935bc64e8`.
- Target development environment: Ubuntu 24.04, ROS 2 Jazzy, GLIM CPU, Nav2.
- New opt-in profile: `src/niihan_slam/config/nav2_dynamic_avoidance_jazzy.yaml`. The original single-stop profile remains unchanged.
- Simulation harnesses, physical motor drivers and external GLIM builds are not bundled.

## Scope
GLIM LiDAR-inertial integration, map projection, localization TF, SmacPlanner2D planning, Regulated Pure Pursuit tracking, mission/dashboard controls, command arbitration, collision monitoring, health supervision and motion-disabled preview gateway.

## Three-zone protection
| Zone | Forward extent | Linear limit | Angular limit |
| --- | --- | --- | --- |
| Slowdown | 1.50 m | 0.070 m/s | 0.20 rad/s |
| Caution | 1.00 m | 0.035 m/s | 0.10 rad/s |
| Stop | 0.60 m radius | 0 | 0 |

The two limit zones select forward, reverse or rotation geometry from requested velocity; stop geometry is circular. Each uses a minimum of three scan points. Dimensions are measured from base_nav, not from the robot body. These are simulation parameters, not certified stopping distances.

## Evidence from seaport simulation
Reported terminal observations from 2026-12-10, not a fresh automated test or physical commissioning:
- Collision monitor lifecycle active; all three geometry topics published in base_nav.
- Slowdown and caution state transitions observed, including clearance.
- Slowdown: requested 0.135 m/s -> protected 0.070 m/s -> simulation gateway command 0.070 m/s (48.1% command reduction). Additional samples 0.123 and 0.111 m/s were limited to 0.070 m/s.
- Clear: requested 0.200 m/s -> protected 0.200 m/s -> gateway command 0.200 m/s. These are commanded velocities, not measured physical speeds.
- Mapping, localization and waypoint navigation demonstrated in the external seaport harness. Earlier baseline offline regression: 18 passed; rerun at the delivery revision before acceptance.
- Zero commands were observed but no correlated StopZone activation was captured. Do not claim critical-stop verification or guaranteed mission resumption.

## Outstanding work and limitations
- Correlated caution enforcement, critical stop, angular and reverse cases, measured braking and latency, dropout and fault recovery.
- Repeated zone transitions near boundaries; investigate stability. Unexpected reverse motion observed; backup recovery is a possible cause, not confirmed.
- Persistent obstruction rerouting, bounded waiting/replanning and automatic mission resumption require validation. Zone protection is reactive, not obstacle tracking or guaranteed rerouting.
- Gazebo and dashboard zone overlays not implemented; polygon topics are available for RViz.
- Clean target-controller build, Docker packaging, hospital integration with this exact standalone stack, hardware I/O calibration, independent emergency stop and physical commissioning pending.
- The preview gateway is hard-disabled; never connect an actuator to its topics. Keep the drive disconnected for initial integration. Review [release gates](RELEASE_GATES.md).

## Acceptance and traceability
Use the exact source checkpoint, record resolved dependency versions, run `bash scripts/verify_offline.sh`, and document the target hardware, configuration, external adapters, logs and ROS bags. The source ZIP does not include dependencies or runtime test evidence. No deployment approval until applicable release gates are satisfied.
