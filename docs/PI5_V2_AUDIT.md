# Pi 5 integration audit and file plan

Source baseline `feat/pi5-odometry-fusion-config` at `19222719671e95dda711fe12da2c6524fb69385c`. The 25 December Rev2 handover records a live edit of `40326f1`. A startup log establishes process creation only. Neither the edited driver containers nor a measured sensor rig, actual site Nav2 file, or complete edits of the senior's Python modules were supplied.

| Rev2 area | Finding at baseline | Implementation decision and files |
|---|---|---|
| §§1–4, C, hardware topics | Partial. Topics spread across launch, ROS nodes, tuning YAML, GLIM JSON and Compose. Health and gateway use raw encoders. | Add a Pi topic contract and node allowlist under `deploy/pi5`. Apply validated routes to actual producers and consumers in `niihan_slam/pi_config.py` and `navigation_preview.launch.py`. Lock safety, command and map endpoints. |
| Node parameters | Partial. Adapter projection, supervisor timeout, arbiter watchdog, gateway caps, map resolution/storage and dashboard pose/arrival checks have embedded defaults. | Resolve host values through the launch builder. Preserve ROS declarations as legacy defaults. Keep fixed frames, current clock policy, health, heartbeat, safety and map identity requirements. |
| Nav2 and tuning | Partial. Five validated overlays, no Pi-specific layout. The installed dynamic-avoidance profile supplies plugins, BTs, collision routing and frames. | Extend `tuning.py` for the Pi split layout. Use a bounded `nav2/nav2.yaml` overlay. Reject arbitrary replacement of the collision chain, behavior plugins or speed limits. Preserve legacy and simulation loaders. |
| Timing and physical drive | Conflict. Rev2 logged enabled drive. `timing_config.py` requires observer-only hardware with factory limits. `common_nodes.py` also blocks enabled physical drive. | Mount the hardware profile, keep both independent checks, explicit false, preview-only remap, startup E-stop, lease, geofence, speed and fault gates. Do not copy trial enabling changes. |
| Appendix A and §9 | Missing physical model. The package already installs URDF assets and has RSP and Xacro dependencies. Simulation has its own publisher. | Add `niihan_description/robot_model.py`, a deliberately incomplete Xacro template and a hardware-only launch path. Validate fixed sensor chains and GLIM extrinsics. Keep external ownership explicit. |
| Odometry and mapping | Already implemented. The senior's earlier control flow predates EKF. | Keep `tf_filter.py` in charge of /odom and both base branches. Keep EKF TF off, GLIM TF private, Map Bridge subscribed to /odom, and saved-map localization independent. Guard authority conflicts. |
| §§5–6, 10 and B | Partial. Non-root Jazzy, overlays and pipefail exist. Editor, consistent duplicate handling and shutdown-safe staging needed. | Update `Dockerfile`, `run_industrial_preview.sh`, launch cleanup and startup diagnostics. Keep /opt/niihan and read-only mounts. Host edits persist. No live code patching or docker commit. |
| Install and upgrades | Partial. Flat handover copy, fixed paths, no migration of old config owners, digest reinstalled. | Update `compose.yaml`, `manage.sh`, `package_pi5.sh` and a host installer. Package vetted nested templates separately from runtime data. Preserve existing site files and reject conflicting copies. |
| §§7–8 | External. Handover does not establish receipt, QOS, time accuracy, authority, lifecycle readiness or working motors. | Add offline tests, an isolated image smoke check, a Pi guide and a validation record. Leave hardware checks pending until measured. |

## Before

```mermaid
flowchart TD
  A["Compose flags"] --> L["Preview launch"]
  T["Five tuning files"] --> L
  D["Installed timing and node defaults"] --> L
  L --> G["GLIM and EKF"]
  G --> C["Odometry coordinator"]
  X["External sensor TF"] --> C
  C --> N["Nav2"]
  N --> P["Protected preview route"]
```

## After

```mermaid
flowchart TD
  H["Host config mounted read-only"] --> V["Pi validation"]
  V --> R["Measured URDF or Xacro"]
  R --> S["Robot state publisher"]
  V --> G["GLIM"]
  V --> W["Wheel input"]
  G --> F["Validated EKF inputs"]
  W --> F
  F --> E["Local EKF"]
  E --> C["Odometry coordinator"]
  S --> C
  C --> N["Nav2 via /odom"]
  W --> A["Health and gateway feedback"]
  N --> B["Arbiter and collision monitor"]
  B --> P["Disabled preview gateway"]
  A --> P
```

The second diagram shows EKF mode. Single-source modes bypass the filter. Global correction is independent of local mode. In mapping the coordinator uses GLIM correction. In saved-map mode the saved localizer publishes map to odom.

## Ownership and retained constraints

- The Pi uses one read-only configuration root. Explicit duplicate paths are accepted by the wrapper only if they resolve textually to the selected managed path. A different path fails. The generic wrapper still accepts explicit GLIM and site files, and simulation uses its original five YAML files and external robot description.
- Topic names occur in Python as canonical remap sources. Editable endpoints are resolved once from topics.yaml. Protected rows are exact-match assertions. Health checks retain canonical identifiers internally while subscribing through the same remaps. The dashboard battery input belongs to the topic contract. Scan heights stay in sensor_params.yaml. Calibration and private credentials are never exported from a live site.
- The Pi Nav2 overlay exposes bounded engineering parameters. A full external file must retain the installed profile's protected structure and values. The launcher sets the clock, scan and cliff inputs, footprint, coupled inflation, BT files, wait-only industrial recovery, unknown-space restriction and selected-to-safe collision route. GLIM uses private TF with zero offset and localization-specific mapping switches. EKF and wheel modes do not add a second raw IMU update.
- The model provides static mounts. ROS graph checks run twice per second on the dedicated domain. Unexpected publishers, duplicate endpoints or invalid TF edges stop the measured preview. No fused public output is admitted before required mounts and endpoints appear. Publisher discovery and frame checks are separate. They cannot attribute each TF sample to a particular writer or prevent external processes from starting. Do not share the domain with other robots or unrelated broadcasters.
- Public /odom and the dynamic odom to base_nav and base_footprint edges belong to lio_tf_filter. robot_localization publishes /odometry/filtered with publish_tf false. The hardware timing file remains externally inspectable with factory ceilings locked. Health requires actual raw feedback, drive health, independent permission and cliff status. The gateway remains disabled and remapped even if an operator requests motion.
- Grid dimensions, flat-ground projection, ICP acceptance, frame conventions, command routing, security bind address, core watchdog ceilings, sensor freshness ceilings and lifecycle policy remain implementation constraints. Geometry-specific changes and any relaxation require separate engineering review. The example Xacro intentionally supplies no wheel dimensions or mount values.
- Rev2 root edits, automatic physical activation and committing a running container are excluded. Templates are assembled from tracked public sources. The installer preserves site calibration and matching credentials. Private dashboard state stays in the existing persistent data tree. Driver launch commands and actuator configuration must come from the hardware team.
