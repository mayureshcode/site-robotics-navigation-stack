# Physical deployment hardening — simulation-first acceptance

**Status: engineering candidate, no hardware release.** This document supersedes
the older industrial preview instructions about automatic resume and gateway
configuration. The physical preview output is hard-disabled; even a manually
started MotionGateway rejects enabled output with a physical clock. No actual
motor driver, independent safety circuit, safety certification or physical
commissioning is provided by this branch.

## Implemented controls and limitations

- Hardened industrial preview starts with software stop and a latched motion
  guard. Explicit software clear and a separate idle guard reset are required.
  Health, independent wheel feedback, map policy, exclusive lease, motion
  intent and TF freshness are required. Reset never replays a stored command.
- Continuous steady-clock watchdogs inhibit output on loss of health, lease,
  wheel feedback, map/TF, intent heartbeat or protected command stream. Faults
  latch; input recovery alone does not reset. Guard status is published on
  the gateway's private guard_status topic.
- Final gateway checks site boundary and exclusion polygons independently of
  Nav2, and applies the lowest applicable speed caps. A conservative simulation
  approach margin includes footprint, uncertainty and modeled braking distance.
  The model is NOT measured stopping distance; defaults are simulation-only.
  Acceleration increase is limited; protective reductions and zero are immediate
  at the command level. No physical deceleration guarantee.
- Critical obstacle event asserts software stop, cancels navigation and
  requires supervised review. Automatic obstacle resume is deliberately off:
  CollisionMonitor state events are not continuous fresh-clearance evidence.
  No blind backup or recovery spin in the supplied trees; hardened behavior
  server loads wait only. Controller heading rotation remains, subject to
  collision protection; test its swept geometry.
- Reject duplicate sensor acquisition timestamps in hardened health checks,
  require independent wheel odometry, require positive SAFE cliff state and
  external safety-permission heartbeat in the physical-clock preview.
- Detect discontinuities in map pose and inhibit motion. In saved-map mode,
  require fresh accepted registration status. Discontinuity requires stopped
  relocalization and coordinated restart, not a blind reset. Neither the
  heuristic nor fresh registration proves absolute accuracy or slip detection.
- Fingerprint occupancy data and geometry and match to SLAM status before
  associating a map with a mission. Only the checksum-verified current
  checkpoint can load in hardened mode. Map fingerprints are integrity
  associations, not signatures or DDS authentication.
- Require motion intent for manual commands or dashboard-owned navigation;
  this reduces accidental direct-goal motion when idle. DDS is still a trusted
  boundary: spoofing topics, actions or services is not prevented by this.
- Disable periodic map autosave in hardened mode; explicit save/trial save
  and shutdown checkpoint remain. Map and capture persistence check free
  space. Directory fsync and file checksums improve map durability. Full quota,
  retention, log rotation, audit compaction and backup/restore remain pending.

## Controlled simulation setup

Use the previous working Gazebo seaport/hospital environment and external
sensor/drive adapters in an isolated domain. Do not start this with physical
actuators connected. Build the new branch in a separate worktree/overlay using
the pinned GLIM dependencies and ROS Jazzy. Do not source the old standalone
overlay as the new code. Run scripts/verify_offline.sh first.

Create private credentials (outside the repository):
    python3 scripts/create_api_credentials.py "$HOME/.config/niihan-hardening"
    export NIIHAN_API_SECURITY_CONFIG="$HOME/.config/niihan-hardening/security.json"
    export NIIHAN_API_STATE_DIR="$HOME/.local/share/niihan-hardening"
    export ROS_DOMAIN_ID=190
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

Start the existing secure preview runner, providing the actual calibration,
identity and map directory:
    scripts/run_industrial_preview.sh use_sim_time:=true mode:=mapping \
      environment_id:=seaport-hardening \
      glim_config_dir:=/absolute/glim/config \
      site_identity_file:=/absolute/site_identity.txt \
      map_directory:=/absolute/maps \
      navigation_scan_topic:=/niihan/navigation/scan \
      guard_status_topic:=/simulation_motion_gateway/guard_status

The runner forces industrial mode, secure dashboard, dynamic avoidance
configuration and inactive Nav2 startup. Start Gazebo and the sensor adapter
using the previously verified simulation commands; all nodes must share the
same clock/domain. Activate Nav2 lifecycle only after valid sensor streams
and TF are established. Check all eight lifecycle nodes. Start the separate
simulation-only drive gateway in the NEW overlay with the previously tested
selected/safe/drive routing and all three flags hardened_mode, require_control_lease
and require_spatial_policy true. The preview gateway stays disabled.
The separate gateway must be named simulation_motion_gateway. Do not use
the old simulation gateway or direct Nav2 goals to drive the simulated robot.
Do not connect the simulation drive adapter to real hardware.

Use the supplied read-only API probe first. Then run the console in the same
local machine:
    python3 scripts/simulation_api_console.py --token-file "$HOME/.config/niihan-hardening/operator.token"

The console verifies simulation time and acquires/renews an operator lease.
It does not automatically send a goal, set a boundary, clear stop or reset.
Type status to see current pose/map/policy/guard. Enter explicit JSON API
commands as specified in INDUSTRIAL_API_INTEGRATION.md. The console supplies
the current map_id if absent. While stopped, set an approved boundary, no-go
zones and speed zones using the actual simulated map (not invented coordinates).
Confirm map policy, inspect readiness, then explicitly clear software stop.
With no active goal, stationary fresh wheel feedback and all guards healthy,
call the local simulation gateway reset from a separate trusted terminal:
    ros2 service call /simulation_motion_gateway/reset_fault std_srvs/srv/Trigger '{}'
    ros2 topic echo /simulation_motion_gateway/guard_status --once

Inspect latched=false, prerequisites=true and enabled=true before any goal.
The reset cannot start motion. Use explicit API commands to set mode and
submit a small safe waypoint. A critical obstacle is a stop requiring
operator review, cancellation and deliberate clear/reset/new goal; do not
assume automatic continuation. After any fault, verify the cause and that
the prior Nav2 action is terminal before reset. Localization jumps require
coordinated stopped restart. Quit the console to stop/release; failure to
renew the lease must also inhibit output.

The existing static browser dashboard is a legacy frontend. The console is
a local integration harness, not the production operator application.

## Acceptance sequence (all pending on this revision)

1. Clean Jazzy build; verify actual source SHA and installed package paths.
2. No motion at boot, during reset, after dashboard/health/monitor loss,
   after stale wheel/TF/scan and after recovery without acknowledgement.
3. Reject idle direct goals as a source of drive intent; verify command graph
   and no alternative physical path. DDS permissions remain a release blocker.
4. Clear path, small waypoint, multi-waypoint mission and arrival evidence.
5. Outer/middle limits, critical stop, persistent obstacle stop, narrow
   corridor, rear/turning coverage; no automatic resume in this profile.
6. Boundary and no-go exclusion, overlapping speed zones, mismatch and
   corruption rejection, localization jump and saved-map restart.
7. API authentication, exclusive lease, duplicate IDs, camera/battery
   freshness, capture persistence, dock approach, reconnect and fault status.
8. Capture targeted evidence with SHA, configuration, selected/safe/drive,
   wheel odometry, health, guard status, collision state, plan, map and TF.
   Avoid duplicate raw clouds and the bridge-only /niihan/gazebo_cmd_vel topic.
9. Repeat in the hospital with its own configuration and approved geometry.
10. Only after simulation acceptance: build and validate the AMD64 preview
    container, archive manifest and image digest. ARM64 needs its own build.
    A preview image cannot operate physical motors.

## Physical interface and release requirements (not implemented by pretending)

See hardware_manifest_template.json. Fill only measured hardware values and
attach calibration and safety acceptance records. Robot I/O must supply
calibrated /tf_static, timestamped LiDAR, IMU, /niihan/wheel/odom,
 /niihan/drive/healthy and (for physical review) independent safety permission
 and a positively safe cliff state. BMS, GNSS, cameras and motor enable/fault
 feedback must come from actual devices. The safety permission topic is
 diagnostic, not an independent safety-rated circuit. Controls engineers
 must implement actual motor transport, local watchdog, stop hardware,
 measured braking, motor disable, safe reset and device authentication.
 Establish one owner per TF, sensor and drive topic. No GPIO/serial/CAN or
 actuator mapping may be assumed from simulation.

Remaining hard release blockers: measured safety envelope and certified
 protective devices as required by risk assessment, physical driver and
 firmware, wheel-slip/absolute localization validation, continuous qualified
 obstacle clearance and approved persistent-detour policy, physical speed
 and braking, TLS and DDS permissions, multi-camera/charging and outstanding
 client acceptance, host supervisor, resource/endurance tests, storage
 retention, complete Docker build/runtime and rollback. No release tag or
 physical enable until evidence is approved by the commissioning team.
