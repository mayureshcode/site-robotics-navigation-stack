# Simulation dashboard reliability overlay

The simulation image applies `patch_dashboard.py` to its installed dashboard files
at build time. The underlying ROS source, hardware Dockerfile, navigation
configuration, security credentials and motion gateway are unchanged. Exact
source anchors are checked; incompatible upstream changes fail the build instead
of silently skipping the overlay.

Changes:

- DDS uses UDPv4 by default in this simulation image (no Fast DDS SHM lock
  dependency). A Compose override can still set the environment explicitly.
- Avoid serializing unchanged occupancy grids and captures in each telemetry
  cycle; compact JSON messages and yield between writes.
- Limit WebSocket camera and point-cloud previews to two updates per second
  per client. ROS sensor streams and GLIM/Nav2 inputs are unaffected.
- Skip 3D rendering while the 3D view or browser page is hidden.
- Replace blocking browser confirmations with explicit, nonblocking
  confirmations bound to the current session, map and displayed boundary.
- Report map identity, invalid grid, telemetry staleness and disconnect errors
  separately. A rejected or expired confirmation is not retried automatically.
- Renew control earlier; preserve the 1-second map-command/renewal response
  limits, 1.5-second telemetry disconnect threshold and original server lease,
  map verification, e-stop and guard checks.

## Install on an existing simulation checkout

Start Docker Desktop and verify `docker info` first. From the repository root:

```sh
git pull --ff-only
docker compose -f compose.simulation.yaml down
docker compose -f compose.simulation.yaml build --build-arg NIIHAN_BUILD_JOBS=1 testyard
docker compose -f compose.simulation.yaml up --no-build testyard
```

Use the same architecture and headless environment settings as the previous
successful image build. Do not add `-v` to down: keep the separate scene data
volumes. Open another terminal at the repository root, run check.sh, then
activate_nav2.sh, then check.sh again. Authenticate in a fresh browser tab and
acquire control; keep motion inhibited until the map and boundary are approved,
the emergency stop is cleared and the simulation guard reset is confirmed.
The new inline confirmation requires a separate Confirm click. Never bypass a
failed guard or repeat a command automatically.

## Offline checks

```sh
python3 docker/simulation/test_dashboard_overlay.py
```

Node.js is optional for the extra JavaScript syntax and confirmation checks.
A Docker runtime test on the target host is still required: verify continuous
telemetry, control renewal, valid map policy, guard state and a short simulated
goal. The overlay does not establish hardware readiness or guarantee that the
host is fast enough for all watchdogs.
