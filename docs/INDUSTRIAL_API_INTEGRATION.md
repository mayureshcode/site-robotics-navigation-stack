# Industrial integration candidate (Jazzy)

**Hardening branch:** read [PHYSICAL_DEPLOYMENT_HARDENING.md](PHYSICAL_DEPLOYMENT_HARDENING.md) first. Its simulation startup, explicit reset and conservative recovery rules supersede older obstacle-resume and gateway instructions below.

This branch extends the existing standalone navigation stack. It is an integration
candidate, not a commissioned vehicle or a safety-certified controller.
Physical actuation remains hard-disabled in navigation_preview.launch.py.
Do not connect actuators to preview or internal command topics.

## Client API v1.3, section 7.1
The original WebSocket JSON API is preserved in loopback-only legacy mode.
Secure mode uses the same WebSocket port (8081) with additive commands and
fields. This is a proposed extension contract, not yet accepted by the client.
The original dashboard JavaScript is a legacy client; secure mode is for the
client integration/probe and needs a frontend authentication/lease adapter.
No Core API REST service or perception engine is claimed.

| ID | Implemented source interface | Remaining validation/limitation |
|---|---|---|
| R1 | battery from /niihan/battery/state BatteryState | hardware BMS and stale-data tests |
| R2 | robot_serial, board_id parameters and robot_info | populate measured commissioning identity |
| R3 | front camera catalogue and mounting height parameter | additional physical cameras not supported |
| R4 | frame name, acquisition stamp, matching-time TF pose or null | camera calibration, bandwidth, frame timing |
| R5 | set_waypoint_capture, capture_done and get_capture, persisted JPEG/metadata | front view only, run live arrival/capture tests |
| R6 | site boundary + set_no_go_zones, combined keepout mask | footprint, path and physical tests |
| R7 | set_speed_zones and final gateway caps, map/TF/heartbeat interlock | gateway must use both required-policy flags; braking margin commissioning |
| R8 | set_dock and return_to_dock (map-bound approach goal) | no charging handshake, docking controller or low-battery return |
| R9 | save_mission/load_mission persist editable route, fence, zones, capture definitions | explicit reload, no active-mission replay |
| R10 | checkpoint UUID, site identity hash, get_map | validate saved localization and map revision workflow |
| R11 | get_gps_alignment from actual calibrated RTK status, map-bound | surveyed manifest and RTK source needed |
| R12 | emitted_utc, ros_time, clock_type on outgoing WebSocket messages | emitted time is not acquisition UTC; simulation is not UTC |
| R13 | named principals, operator/viewer, exclusive lease, request IDs, durable SQLite command outcomes | TLS/authenticated proxy, DDS isolation, operator lifecycle, full audit and alert acknowledgement |

## Secure WebSocket workflow
Create credentials outside the repo:
    python3 scripts/create_api_credentials.py "$HOME/.config/niihan-api"

Set NIIHAN_API_SECURITY_CONFIG to the generated security.json and
NIIHAN_API_STATE_DIR to a private writable directory. Tokens remain outside
Git. Connect to ws://127.0.0.1:8081. Authenticate within 5 seconds:
    {"action":"authenticate","principal":"operator","token":"<private token>"}

A viewer can receive telemetry and read get_robot_info, get_map, get_capture,
get_gps_alignment. An operator must acquire_control with a unique request_id.
Renew using renew_control every second, with a new request_id, until done.
The default 3-second lease is exclusive per connection. Release, expiry and
disconnect assert software stop. Secure startup asserts software stop.
Each mutating request must contain a unique request_id. Accepted commands are
journaled by principal and ID before dispatch; duplicates are not replayed.
A command acknowledgement is not a motion completion. Watch telemetry.
No raw token is included in logs. Use an authenticated TLS proxy; ROS/DDS
access must be restricted to trusted robot processes. This is not SROS2.

Obtain the active map_id from fresh telemetry. While stopped and no action active,
set_geofence with polygon and map_id, set_no_go_zones with polygons and map_id,
set_speed_zones with zones and map_id. Each speed zone contains polygon,
linear_limit_mps and angular_limit_radps; overlaps use the lowest caps.
confirm_map_policy with map_id verifies pose and waypoint bounds and is required
before clear_estop with map_id. Send map_id on all motion and plan editing
commands. A new map identity invalidates the policy. reset_map_policy or
load_mission explicitly replaces the previous coordinate context. Restore
only a matching map. Clear software stop explicitly and do not replay commands.
Legacy map checkpoints without site identity are refused in industrial mode.

Save a plan with save_mission {name,map_id}; load_mission returns editable
waypoints and zones, not a running mission. For a capture use set_waypoint_capture
{id,map_id,camera_name:"front",side:"front"} while stopped, then write/start.
A successful fresh image at verified arrival persists an evidence record and
emits capture_done; get_capture {capture_id} retrieves its metadata and image.
Unsupported views reject explicitly. For return to base, set_dock
{dock_id,map_id,x,y,z}, then return_to_dock {dock_id,map_id}; this is only an
approach waypoint, not precision docking or charging.

## Start and validate
Use Ubuntu 24.04/Jazzy, native Nav2, pinned GLIM dependencies. Build using a clean
workspace. Run bash scripts/verify_offline.sh. The launcher:
    scripts/run_industrial_preview.sh use_sim_time:=true mode:=mapping \
      environment_id:=seaport-review glim_config_dir:=/absolute/calibrated/config \
      site_identity_file:=/absolute/site_identity.txt map_directory:=/absolute/maps \
      navigation_scan_topic:=/niihan/navigation/scan

External calibrated TF, IMU, LiDAR, wheel odometry and drive-health are required.
Nav2 starts inactive. Confirm fresh /odom, /niihan/navigation/scan and map TF,
then call lifecycle_manager_navigation/manage_nodes with STARTUP (command 0).
Verify all 8 managed lifecycle nodes are active. The standalone preview gateway
remains disabled. For authorized simulation only, the separate simulation
gateway must set require_control_lease:=true and require_spatial_policy:=true
in addition to the previously tested safe command remappings. Never use this
configuration as a physical safety enable. Use the existing isolated Gazebo
and sensor/drive adapters. Do not record /niihan/gazebo_cmd_vel.

Run scripts/check_industrial_api.py --token-file <observer.token> in another
terminal to check authentication, robot identity and telemetry without motion.
The branch retains the three-zone Nav2 profile and periodic replanning. An
optional simulation-only obstacle hold cancels the active action on StopZone,
inhibits the secure gateway lease output, and resumes the same goal only after
terminal cancellation, explicit CLEAR, dwell and revalidation. Timeout or
retry exhaustion asserts stop. Persistent critical obstruction is deferred,
not bypassed. Ordinary replanning does not guarantee an approved alternative.
The new hold behavior must be reproduced before handover.

## Container
Dockerfile and compose.yaml target Linux amd64, Ubuntu 24.04/Jazzy, CPU GLIM.
Provide a read-only site config directory with glim/, site_identity.txt and
digest-only security.json; provide writable data directory owned by uid 10001.
Build: docker compose build. Start: docker compose up.
The host network mode is intentional for trusted local ROS DDS and loopback
API; no privileged devices or physical motor output. A host-side external I/O
harness must publish sensor/drive-health streams. Docker health checks report
supervisor readiness, not commissioning approval. No automatic restart.
Base image and apt package versions must be pinned to resolved digest/manifest
after a successful build. ARM64/Raspberry Pi needs a separate measured build.

## Release gate
Offline source tests are not evidence of ROS runtime behavior. Required: clean
Jazzy build; API negative and positive integration tests; repeatable seaport
and hospital missions; obstacle stop/hold/clear/resume/timeout; forward,
reverse, turn and narrow corridor tests; stale sensors and dashboard crash;
rejected incompatible map; speed and keepout enforcement on final drive;
recorded navigation and actual wheel velocity; container build/start/restart;
resource/thermal tests on target; independent physical E-stop, braking,
sensor coverage and client acceptance. Do not promote until recorded.
