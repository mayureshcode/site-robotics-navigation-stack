# Pi 5 commissioning review and implementation plan

Reviewed against `feat/pi5-hardware-integration-v2` at `30d24a4`. Baseline offline suite passed 156 tests before source edits. The drive team owns the driver, motors, hardware stop circuit, independent safety permission and loss-of-command response. No hardware was connected.

| File | v2 finding | Planned v3 change |
|---|---|---|
| hardware_pi5.yaml, timing_config.py | Startup enable must be false or profile validation aborts. Hardware clock and limits are fixed. | Keep cold start disarmed. Add optional hardware operating mode and separate site approval for AUTO. Default old files to preview. |
| pi_config.py | Protected topics, calibration acknowledgement and one source per setting. | Keep validation and reserve the private commissioning channel. Reject conflicts. |
| navigation_preview.launch.py | Forces drive off and redirects every output to preview. | Only a secured, validated physical Pi profile may select the external drive route. Share a fresh authorization key with just the dashboard and gateway. Keep Nav2 activation manual. |
| common_nodes.py, commissioning.py | Physical enable raises. Gateway has a startup latch and reset but no separate authorization. Health already checks independent safety, drive, wheel and cliff. | Keep all interlocks, validate frames and graph ownership, distinguish reset, arm and disarm, invalidate commands and authorization on loss. Report reasons even before sensors connect. |
| command_arbiter.py | All cached sources compete by priority. | Require a fresh selected manual or AUTO source on Pi commissioning only. Drop cached commands on transitions. |
| dashboard_node.py, ros_bridge.py | Operator lease and request audit exist. Only simulation exposes guard reset. | Bind hardware requests to the authenticated owner, approved map and gateway state. Reject motion in preview. Add physical control and diagnostics without exposing arbitrary services. |
| dashboard.js | Only simulation operator or observer. | Explicit hardware role selection, disarmed indicators and prerequisite display, patrol choices. Keep existing layout and simulation stream overlay. |
| mission_manager.py, ros_bridge.py | Final arrival ends the mission. Pause, cancel and arrival verification already exist. | Reuse the state machine. Validate each new leg and full return before dispatch. Keep cycles in memory only. |
| run_industrial_preview.sh, deploy/pi5/manage.sh, scripts/package_pi5.sh | Only preview banners. Host waits for a literal preview log entry. | Report configured mode and disarmed startup, keep launch argument restrictions, provide operator and Nav2 commissioning steps, extend isolated smoke test. |
| compose.yaml, deploy/pi5/compose.yaml, Dockerfile | Host networking, local discovery, mounts and dropped capabilities already support the interface. | Retain all protections and Pi mount. Keep the legacy root profile. Version the Pi image and separate service liveness from motion health. |
| tests, docs | Existing preview assertions, package smoke and offline regression suite. | Keep baseline tests, add isolated mode, safety, API, patrol and packaging coverage. Separate hardware acceptance from software results. |

## Before

```mermaid
flowchart TD
  A[Nav2] --> B[Arbiter]
  C[Manual] --> B
  B --> D[Collision monitor]
  D --> E[Disabled hardware gateway]
  F[Health and safety] --> E
  E --> G[Preview topic only]
```

## Implemented Pi path

```mermaid
flowchart TD
  N[Nav2] --> A[Arbiter]
  M[Manual] --> A
  A --> C[Collision monitor]
  C --> G[Motion gateway]
  H[Health and wheel feedback] --> G
  S[Independent permission and stop] --> G
  O[Operator lease and authorization] --> G
  G --> P[Preview route]
  G --> Q[Commissioning route]
  Q --> D[External drive container]
  D --> H
```

The two routes are mutually exclusive. Startup requires valid files, model and calibration. Absent live inputs must inhibit motion while leaving diagnosis possible. Existing simulation keeps its separate gateway. The physical command consumer must independently time out on loss of the navigation process. Application checks do not replace a hardware stop.
