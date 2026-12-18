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

## Diagnosing intermittent disconnects

Open http://localhost:8080 in one fresh tab. For the first run, uncheck
**Camera and 3D** before signing in. The dashboard starts on **2D NAV MAP**.
Keep the simulation stationary with E-stop engaged. Acquire control and observe
telemetry for several minutes. Release control and confirm the dashboard stays
authenticated in read-only mode. A release still stops the robot. Use
**Disconnect** to sign out, then repeat with previews enabled.

The browser negotiates a separate authenticated preview socket which rejects
commands. Preview loss falls back to the 2D map. Only the 3D display is sampled
to at most 3,000 points. The primary socket carries commands, telemetry and
changed grids encoded as signed bytes. Older clients retain the combined feed.
No control session is automatically restored after a loss.

If the primary connection drops, record the banner and run these commands from
the checkout in PowerShell or a Mac terminal. Never share operator tokens.

```sh
docker compose -f compose.simulation.yaml ps -a
docker compose -f compose.simulation.yaml logs --since 5m testyard
docker compose -f compose.simulation.yaml exec -T testyard bash /opt/site-sim/scripts/check.sh
```

Look for "Simulation dashboard control ended" and "Simulation dashboard preview
ended". A telemetry gap indicates missing updates in the browser. An
acknowledgement timeout means the browser did not receive a renewal response
in time. A protected_command_timeout from the motion gateway is a separate
fault. Keep motion inhibited while investigating it.

## Browser regression test

On a development machine with Python, websockets, Playwright and Chromium,
run the following from the checkout. The test uses temporary credentials,
loopback sockets, a simulated ROS bridge and the real session database.
It does not require a running simulator.

```sh
python3 docker/simulation/check_dashboard_streams.py
```
