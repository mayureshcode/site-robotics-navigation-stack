let ws = null;
let isConnected = false;
let mode = "MANUAL";
let estopActive = true;
let authenticated = false, ownsControl = false, renewTimer = null, latestTelemetry = null, pendingRenew = null;
const readOnlyActions = new Set(['get_map','get_robot_info','get_capture','get_gps_alignment']);
let nav2Ready = false;
let simulationOperator = false;
let hardwareOperator = false;

// DOM Elements
const elConn = document.getElementById('conn-status');
const elMode = document.getElementById('mode-status');
const elLoc = document.getElementById('loc-status');
const elNav = document.getElementById('nav-status');
const btnEstop = document.getElementById('btn-estop');
const btnClearEstop = document.getElementById('btn-clear-estop');
const btnManual = document.getElementById('btn-mode-manual');
const btnAuto = document.getElementById('btn-mode-auto');
const camStream = document.getElementById('camera-stream');
const wpList = document.getElementById('wp-list');
const missionState = document.getElementById('mission-state');
const missionProgress = document.getElementById('mission-progress');
const gfState = document.getElementById('gf-state');

// State
let robotPose = {x: 0, y: 0, z: 0, yaw: 0};
let mapData = null;
let waypoints = [];
let geofencePolygon = [];
let waypointSignature = null;
let waypointTableSignature = null;
let geofenceSignature = null;
let missionIsRunning = false;

// Interactions
let interactionMode = "NONE"; // NONE, ADD_WP, SET_GOAL, CREATE_GF
let tempPolygon = [];

// 3D Viewer
let viewer3d = null;
let viewer2d = null;

window.addEventListener('load', () => {
    viewer2d = new Viewer2D('map-canvas');
    viewer2d.setOnClickCallback(onMapClick);
    // An unavailable CDN or WebGL context must not disable the 2D planner.
    try {
        viewer3d = new Viewer3D('three-canvas-container');
        viewer3d.setOnClickCallback(onMapClick);
    } catch (error) {
        document.getElementById('map-status-3d').textContent = '3D VIEW UNAVAILABLE';
        console.warn('3D viewer unavailable:', error);
    }

    // Tab switching
    const tabBtns = document.querySelectorAll('.tab-btn');
    tabBtns.forEach(btn => {
        btn.addEventListener('click', () => {
            document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));
            document.querySelectorAll('.view-container').forEach(c => c.classList.remove('active'));

            btn.classList.add('active');
            const target = document.getElementById(btn.dataset.target);
            target.classList.add('active');

            if (btn.dataset.target === 'view-3d' && viewer3d) {
                viewer3d.onWindowResize();
            } else if (btn.dataset.target === 'view-2d') {
                viewer2d.onWindowResize();
                viewer2d.requestRender();
            }
        });
    });
    if (!viewer3d) document.querySelector('[data-target="view-2d"]').click();
    document.getElementById('btn-fit-map').addEventListener('click', () => viewer2d.fitMap());
    const panel = document.createElement('section');
    panel.style.cssText = 'padding:10px;background:#202936;color:white;display:flex;flex-wrap:wrap;gap:8px;align-items:center';
    panel.innerHTML = '<strong>SECURED SESSION</strong><select id="secure-principal"><option value="operator">Simulation operator</option><option value="observer">Read-only observer</option><option value="hardware">Commissioning operator</option></select><input id="operator-token" type="password" autocomplete="off" placeholder="Access token"><button id="secure-connect">Connect / authenticate</button><button id="secure-acquire">Acquire control</button><button id="secure-release">Release control</button><button id="secure-confirm">Approve map policy</button><button id="secure-reset">Reset simulation guard</button><span id="secure-state">Disconnected</span>';
    panel.insertAdjacentHTML('beforeend', `
        <span id="hardware-controls" hidden>
          <button id="hw-reset" disabled>Reset hardware fault</button>
          <button id="hw-arm" disabled>Arm physical drive</button>
          <button id="hw-stop" disabled style="background:#faad26">Disarm and stop</button>
        </span>
        <span id="drive-checks" style="flex-basis:100%;font-size:13px"></span>`);
    const start = document.getElementById('btn-start-mission');
    start.insertAdjacentHTML('beforebegin', `
        <div style="grid-column:1/-1"><label>Patrol <select id="patrol-mode">
          <option value="once">Once</option><option value="count">Total cycles</option>
          <option value="continuous">Continuous</option></select></label>
        <input id="patrol-count" type="number" min="1" max="10000" step="1" value="2"
               aria-label="Total patrol cycles" style="width:70px" hidden></div>`);
    document.getElementById('patrol-mode').onchange = e => {
        document.getElementById('patrol-count').hidden = e.target.value !== 'count';
    };
    document.body.prepend(panel);
    document.getElementById('secure-connect').onclick = () => {
        if (ws && ws.readyState !== WebSocket.CLOSED) { showCommandStatus('Disconnect or release the current session first.'); return; }
        const input = document.getElementById('operator-token');
        const token = input.value.trim();
        input.value = '';
        if (token) connectWebSocket(token, document.getElementById('secure-principal').value);
    };
    document.getElementById('hw-stop').onclick = () => sendCommand({action:'disarm_hardware'});
    document.getElementById('hw-reset').onclick = () => sendCommand({action:'reset_hardware_guard'});
    document.getElementById('hw-arm').onclick = () => {
        confirmHardware('arm_hardware', 'Confirm the robot is stationary, the area is clear and the independent stop is available.', 'Arm physical drive');
    };
    document.getElementById('secure-acquire').onclick = () => sendCommand({action:'acquire_control'});
    document.getElementById('secure-release').onclick = () => sendCommand({action:'release_control'});
    document.getElementById('secure-confirm').onclick = () => {
        if (hardwareOperator) return confirmHardware('confirm_map_policy', 'Approve this map and operating boundary?', 'Approve');
        if (confirm('Approve the displayed map and operating boundary?')) sendCommand({action:'confirm_map_policy'});
    };
    document.getElementById('secure-reset').onclick = () => {
        if (confirm('Reset simulation motion guard while stationary and clear of obstacles?')) sendCommand({action:'reset_simulation_guard'});
    };
    window.addEventListener('pagehide', () => { if (ws) ws.close(); });
});

// Native confirm pauses renewals. Never keep a pending approval across sessions.
function confirmHardware(action, question, label) {
    const map = latestTelemetry?.map_id, session = ws, guard = latestTelemetry?.motion_guard;
    if (!ownsControl || !map || !guard?.fresh || guard.enabled) {
        showCommandStatus('Acquire control and verify the map and disarmed gateway first.'); return;
    }
    const dialog = document.createElement('dialog');
    dialog.innerHTML = '<form method="dialog"><p></p><button value="cancel">Cancel</button> <button value="yes"></button></form>';
    dialog.querySelector('p').textContent = question;
    dialog.querySelector('[value="yes"]').textContent = label;
    document.body.append(dialog);
    dialog.onclose = () => {
        dialog.remove();
        const current = latestTelemetry?.motion_guard;
        if (dialog.returnValue !== 'yes' || !hardwareOperator || session !== ws ||
                map !== latestTelemetry?.map_id || !current?.fresh || current.enabled) return;
        if (action === 'arm_hardware' && (current.state !== 'ready_for_commissioning' ||
                current.challenge !== guard.challenge)) return;
        sendCommand({action});
    };
    dialog.showModal();
}

function showCommandStatus(message, success = false) {
    const element = document.getElementById('command-status');
    element.textContent = message;
    element.className = `progress-text ${success ? 'ok' : 'error'}`;
}

function sendCommand(command) {
    if (!ws || ws.readyState !== WebSocket.OPEN || !authenticated) {
        showCommandStatus('Dashboard disconnected; command was not sent.');
        return false;
    }
    const action = command.action;
    if (!simulationOperator && !readOnlyActions.has(action)) {
        if (!hardwareOperator) {
            showCommandStatus('Read-only session. Operator access required.'); return false;
        }
    }
    if (!ownsControl && !readOnlyActions.has(action) && !['acquire_control','estop'].includes(action)) {
        showCommandStatus('Acquire exclusive control first.'); return false;
    }
    const mapActions = ['arm_hardware','reset_hardware_guard','set_geofence','clear_geofence','confirm_map_policy','reset_simulation_guard','clear_estop','add_waypoint','update_waypoint','delete_waypoint','reorder_waypoint','clear_mission','write_mission','nav_goal','start_mission','resume_mission','joystick'];
    if (mapActions.includes(action) && (!latestTelemetry?.map_id || mapData?.map_id !== latestTelemetry.map_id || performance.now()-lastTelemetryAt > 1000)) {
        showCommandStatus('Wait for a fresh matching visual map.'); return false;
    }
    const motion = ['joystick','nav_goal','start_mission','resume_mission','return_to_dock'].includes(action);
    if (motion && !motionReady()) { showCommandStatus('Motion inhibited: inspect health, map policy and guard.'); return false; }
    const request_id = crypto.randomUUID();
    ws.send(JSON.stringify({...command, request_id, map_id: latestTelemetry?.map_id || undefined}));
    if (action === 'renew_control') pendingRenew = request_id;
    return true;
}

function updateGeofenceViews(polygon) {
    const signature = JSON.stringify(polygon);
    if (signature === geofenceSignature) return;
    geofenceSignature = signature;
    if (viewer3d) viewer3d.updateGeofence(polygon);
    if (viewer2d) viewer2d.updateGeofence(polygon);
}

function motionReady() {
    const t = latestTelemetry, g = t?.motion_guard;
    if (!authenticated || !ownsControl || !t || performance.now()-lastTelemetryAt >= 1000) return false;
    const matching = hardwareOperator
        ? t.operating_mode === 'hardware_commissioning' && t.clock_type === 'ros_system' &&
          t.slam?.simulation === false && g?.state === 'armed' && t.health_fresh &&
          Boolean(t.map_id) && mapData?.map_id === t.map_id
        : simulationOperator && t.slam?.simulation === true && mapData?.map_id === t.map_id;
    return Boolean(matching && t.pose_valid && t.nav2_ready && !t.estop && t.map_policy_ready &&
        t.hardware_health?.ready && g?.fresh && g.enabled && !g.latched && g.prerequisites);
}
let lastTelemetryAt = -Infinity;
function connectWebSocket(token, principal) {
    const hardware = principal === 'hardware';
    if (hardware) principal = 'operator';
    ws = new WebSocket(`${window.location.protocol === 'https:' ? 'wss' : 'ws'}://${window.location.hostname}:8081`);

    ws.onopen = () => {
        ws.send(JSON.stringify({action:'authenticate',principal,token}));
        token = '';
        elConn.textContent = "AUTHENTICATING";
    };

    ws.onclose = () => {
        isConnected = false;
        authenticated = ownsControl = simulationOperator = hardwareOperator = false;
        document.getElementById('hardware-controls').hidden = true;
        document.getElementById('drive-checks').textContent = '';
        latestTelemetry = null;
        mapData = null;
        interactionMode = 'NONE'; tempPolygon = [];
        pendingRenew = null;
        clearInterval(renewTimer);
        document.getElementById('secure-state').textContent = 'Disconnected — reconnect manually';
        camStream.removeAttribute("src");
        camStream.alt = "Camera disconnected";
        elConn.textContent = "DISCONNECTED";
        elConn.className = "status-badge error";
        document.getElementById('btn-start-mission').disabled = true;
        document.getElementById('btn-pause-mission').disabled = true;
        document.getElementById('btn-resume-mission').disabled = true;
        nav2Ready = false;
        elLoc.textContent = 'LOC: DISCONNECTED';elLoc.className = 'status-badge error';
        document.getElementById('slam-status').textContent = 'SLAM: DISCONNECTED';
        document.getElementById('tel-health').textContent = 'Supervisor disconnected';
        document.getElementById('vel-status').textContent = 'VEL: UNKNOWN';
        elNav.textContent = 'NAV2: UNKNOWN';
        elNav.className = 'status-badge error';
        document.getElementById('map-status-2d').textContent = '2D MAP: DISCONNECTED — DISPLAYING LAST MAP';
        if (joyTimer) { clearInterval(joyTimer); joyTimer = null; }
        isDraggingJoy = false;
        joyKnob.style.top = '50px';
        joyKnob.style.left = '50px';
        // Never reconnect or reacquire control automatically.
    };

    ws.onmessage = (event) => {
        const data = JSON.parse(event.data);

        if (data.type === 'authentication') {
            hardwareOperator = hardware && data.success === true && data.role === 'operator' &&
                data.clock_type === 'ros_system' && data.operating_mode === 'hardware_commissioning';
            simulationOperator = !hardware && principal === 'operator' && data.success === true && data.role === 'operator' && data.clock_type === 'simulation';
            authenticated = hardwareOperator || simulationOperator || (principal === 'observer' && data.success === true && data.role === 'viewer' && ['simulation','ros_system'].includes(data.clock_type));
            for (const id of ['secure-acquire','secure-release','secure-confirm']) document.getElementById(id).disabled = !(simulationOperator || hardwareOperator);
            document.getElementById('secure-reset').hidden = !simulationOperator;
            document.getElementById('hardware-controls').hidden = !hardwareOperator;
            isConnected = authenticated;
            elConn.textContent = authenticated ? (simulationOperator || hardwareOperator ? 'AUTHENTICATED' : 'OBSERVER CONNECTED') : 'AUTH FAILED';
            elConn.className = authenticated ? 'status-badge ok' : 'status-badge error';
            if (!authenticated) ws.close();
            return;
        }
        if (!authenticated) return;
        if (data.type === 'command_response') {
            if (data.action === 'acquire_control' && data.success) {
                ownsControl = true;
                clearInterval(renewTimer);
                renewTimer = setInterval(() => {
                    if (pendingRenew || performance.now()-lastTelemetryAt > 1500) { ws.close(); return; }
                    sendCommand({action:'renew_control'});
                }, 1000);
            }
            if (data.action === 'renew_control' && data.request_id === pendingRenew) {
                pendingRenew = null;
                if (!data.success) ws.close();
                return;
            }
            if (data.action === 'release_control') {
                ownsControl = false; clearInterval(renewTimer); ws.close();
            }
        }
        if (data.type === "telemetry") {
            if (latestTelemetry && latestTelemetry.map_id !== data.map_id) {
                interactionMode = 'NONE'; tempPolygon = [];
                document.getElementById('btn-set-goal').textContent = 'SET SINGLE GOAL';
                document.getElementById('btn-add-wp').textContent = 'ADD WAYPOINT';
                document.getElementById('btn-geofence').style.display = 'inline-block';
                document.getElementById('btn-finish-gf').style.display = 'none';
            }
            latestTelemetry = data; lastTelemetryAt = performance.now();
            const g = data.motion_guard || {};
            document.getElementById('secure-state').textContent =
                (ownsControl ? 'CONTROL OWNED' : 'READ ONLY') + ' | Policy: ' + (data.map_policy_ready?'approved':'pending') +
                ' | Guard: ' + (!g.fresh?'stale':g.latched?'latched ('+g.reason+')':g.state || 'reset') +
                ' | ' + (motionReady()?'MOTION READY':'MOTION INHIBITED');
            if (g.fresh && (g.first_fault || g.failed)) {
                const f = g.first_fault || g.failed;
                const stamp = f.unix_ns ? new Date(f.unix_ns / 1e6).toISOString() : '';
                const limits = f.limit_s == null ? '' : ' age ' + (f.age_s?.toFixed(3) ?? 'unknown') + 's / limit ' + f.limit_s + 's';
                document.getElementById('secure-state').textContent +=
                    (g.first_fault ? ' | First fault ' : ' | Blocked ') + stamp + ' ' + f.prerequisite + limits +
                    (g.failed ? ' | Now: ' + g.failed.prerequisite : '') +
                    (g.latched ? ' | Resolve fault, verify stopped and idle, then request guard reset.' : '');
            }
            updateTelemetry(data);
        } else if (data.type === "map") {
            mapData = data;
            const valid = viewer2d && viewer2d.updateMap(mapData);
            document.getElementById('map-status-2d').textContent = valid ?
                `2D MAP: READY | ${data.width} × ${data.height} | ${data.resolution} m/cell | ${data.frame_id || 'map'}` :
                '2D MAP: INVALID GRID RECEIVED';
        } else if (data.type === "pointcloud") {
            if (viewer3d) {
                viewer3d.updatePointCloud(data.data);
                if (data.pose) viewer3d.updateRobotPose(data.pose.x,data.pose.y,data.pose.z,data.pose.yaw,data.pose.roll,data.pose.pitch);
                document.getElementById('map-status-3d').textContent = data.pose ?
                    `3D CLOUD ${data.stamp.toFixed(2)} s · X ${data.pose.x.toFixed(2)} Y ${data.pose.y.toFixed(2)} θ ${(data.pose.yaw*180/Math.PI).toFixed(1)}°` : '3D POINT CLOUD: READY';
            }
        } else if (data.type === "robot_model") {
            if (viewer3d) viewer3d.updateRobotModel(data);
        } else if (data.type === "joint_states") {
            if (viewer3d) viewer3d.updateJointStates(data.positions);
        } else if (data.type === "camera") {
            camStream.alt = "Forward camera live";
            camStream.src = "data:image/jpeg;base64," + data.image;
        } else if (data.type === "mission_write_response" || data.type === 'command_response' || data.type === 'error') {
            showCommandStatus(data.message, data.success === true);
        }
    };
}

function updateTelemetry(data) {
    const runtimeEl = document.getElementById('runtime-mode');
    if (runtimeEl) runtimeEl.textContent = data.operating_mode === 'hardware_commissioning'
        ? 'PHYSICAL COMMISSIONING' : data.clock_type === 'ros_system' ? 'HARDWARE PREVIEW — DISABLED' : 'SIMULATION';
    const guard = data.motion_guard || {};
    const hw = data.operating_mode === 'hardware_commissioning';
    if (hw && (!motionReady() || data.mode !== 'MANUAL')) releaseHardwareJoystick();
    const idle = hardwareOperator && ownsControl && guard.fresh && guard.stationary &&
        guard.prerequisites && !guard.intent && !guard.enabled && !data.estop;
    document.getElementById('hw-arm').disabled = !idle || guard.state !== 'ready_for_commissioning';
    document.getElementById('hw-reset').disabled = !idle || !guard.latched;
    document.getElementById('hw-stop').disabled = !(hardwareOperator && ownsControl);
    const checks = [`Odom ${data.odometry_mode || 'unknown'}`];
    if (hw) btnAuto.disabled = !data.autonomy_validated;
    else btnAuto.disabled = false;
    if (data.clock_type === 'ros_system') {
        checks.push(hw ? (guard.fresh ? guard.state : 'Gateway stale') : 'Preview only');
        if (hw) checks.push(data.autonomy_validated ? 'AUTO validated' : 'Manual only');
        const signals = data.health_fresh ? data.hardware_health?.checks : {supervisor:false};
        const gates = hw && guard.fresh ? guard.checks : {};
        for (const [key, ok] of Object.entries({...signals, ...gates})) {
            checks.push(`${key} ${ok ? 'OK' : 'BLOCKED'}`);
        }
        if (guard.fresh) checks.push(...(guard.graph_errors || []));
    }
    const detail = document.getElementById('drive-checks');
    detail.style.cssText = 'flex-basis:100%;font-size:13px;max-height:64px;overflow:auto;overflow-wrap:anywhere';
    detail.textContent = checks.join(' · ');
    const slamEl = document.getElementById('slam-status');
    if (slamEl) slamEl.textContent = 'SLAM: ' + ((data.slam || {}).backend || 'unknown');
    const mapState=document.getElementById('tel-map-state');
    const slam=data.slam||{};
    if(mapState)mapState.textContent=`MAP: ${slam.mode||'unknown'} · SITE: ${slam.environment_id||'unset'} · ${slam.map_checkpoint_ready?'SAVED':'not saved yet'}${slam.save_error?' · SAVE FAILED':''}`;
    const health = data.hardware_health || {};
    const gnss = data.gnss || {};
    const healthEl = document.getElementById("tel-health");
    const gnssEl = document.getElementById("tel-gnss");
    if (healthEl) healthEl.textContent = health.ready ? "Sensors ready" : "Motion inhibited: " + ((health.faults || []).join(", ") || "waiting for supervisor");
    if (gnssEl) gnssEl.textContent = "GNSS: " + (gnss.quality || "unknown") + (Number.isFinite(gnss.latitude) && Number.isFinite(gnss.longitude) ? " | " + gnss.latitude.toFixed(7) + ", " + gnss.longitude.toFixed(7) : "");
    const gpsMetrics=document.getElementById('tel-gnss-metrics');
    const dop=v=>Number.isFinite(v)?v.toFixed(2):'N/A';
    if(gpsMetrics) gpsMetrics.textContent=`GPS LOCK: ${gnss.fresh&&gnss.lock?'YES':'NO'} · RTK: ${gnss.fresh&&gnss.rtk_lock?'FIXED':'NO'} · SAT: ${gnss.fresh&&Number.isInteger(gnss.satellite_count)?gnss.satellite_count:'N/A'} · HDOP: ${dop(gnss.hdop)} · VDOP: ${dop(gnss.vdop)}${gnss.simulation?' · SIMULATED':''}`;
    // Pose
    document.getElementById('tel-x').textContent = data.pose.x.toFixed(2);
    document.getElementById('tel-y').textContent = data.pose.y.toFixed(2);
    document.getElementById('tel-z').textContent = data.pose.z.toFixed(2);
    document.getElementById('tel-yaw').textContent = (data.pose.yaw * 180 / Math.PI).toFixed(1);

    document.getElementById('vel-status').textContent = 'VEL: ' + data.velocity.linear_x.toFixed(2) + ' m/s';
    // Vel
    document.getElementById('tel-vel-x').textContent = data.velocity.linear_x.toFixed(2);
    document.getElementById('tel-vel-z').textContent = data.velocity.angular_z.toFixed(2);

    // Status
    const poseValid = data.pose_valid !== false && (!data.localization.health || data.localization.health === 'OK');
    elLoc.textContent = `LOC: ${data.localization.source} ${data.localization.timing || data.localization.health || ''}`;
    elLoc.className = `status-badge ${poseValid ? 'ok' : 'error'}`;

    mode = data.mode;
    if(mode === "MANUAL") {
        btnManual.classList.add('active');
        btnAuto.classList.remove('active');
        elMode.textContent = "MANUAL";
    } else {
        btnAuto.classList.add('active');
        btnManual.classList.remove('active');
        elMode.textContent = "AUTO";
    }

    estopActive = data.estop;
    if(estopActive) {
        btnEstop.style.display = "none";
        btnClearEstop.style.display = "block";
        document.getElementById('btn-start-mission').disabled = true;
        document.getElementById('btn-pause-mission').disabled = true;
        document.getElementById('btn-resume-mission').disabled = true;
    } else {
        btnEstop.style.display = "block";
        btnClearEstop.style.display = "none";
    }

    nav2Ready = data.nav2_ready;
    elNav.textContent = nav2Ready ? "NAV2: READY" : "NAV2: NOT AVAILABLE";
    elNav.className = nav2Ready ? "status-badge ok" : "status-badge error";

    robotPose = data.pose;
    if (viewer3d) viewer3d.updateRobotPose(robotPose.x, robotPose.y, robotPose.z, robotPose.yaw, robotPose.roll, robotPose.pitch);
    if (viewer2d) viewer2d.updateRobotPose(robotPose.x, robotPose.y, robotPose.yaw);

    // Mission
    const m = data.mission;
    missionState.textContent = m.state;
    missionIsRunning = ['RUNNING', 'CANCELLING', 'PAUSING', 'PAUSED'].includes(m.state);
    waypoints = m.waypoints;
    const signature = JSON.stringify(waypoints);
    if (signature !== waypointSignature) {
        waypointSignature = signature;
        if (viewer3d) viewer3d.updateWaypoints(waypoints);
        if (viewer2d) viewer2d.updateWaypoints(waypoints);
    }
    renderWaypointTable();
    const completed = waypoints.filter(waypoint => waypoint.status === 'COMPLETED').length;
    const active = waypoints.find(waypoint => waypoint.status === 'ACTIVE');
    for (const id of ['patrol-mode','patrol-count']) document.getElementById(id).disabled = missionIsRunning;
    const cycle = m.cycle ? `Cycle ${m.cycle}/${m.repeat === 'continuous' ? '∞' : m.repeat} · ` : '';
    missionProgress.textContent = `${cycle}${completed}/${waypoints.length} reached${active ? ` · Active WP ${active.id}` : ''}`;
    const navigation = data.navigation || {state: 'UNKNOWN', message: ''};
    document.getElementById('navigation-status').textContent = `NAVIGATION: ${navigation.state}${navigation.message ? ` — ${navigation.message}` : ''}${Number.isFinite(navigation.xyz_error_m)?` · ${navigation.verification_source||'XYZ'} error ${navigation.xyz_error_m.toFixed(3)} m`:''}`;
    document.getElementById('btn-start-mission').disabled =
        !motionReady() || m.state !== 'READY' || mode !== 'AUTO' || estopActive || !nav2Ready || !poseValid;

    document.getElementById('btn-pause-mission').disabled = !isConnected || m.state !== 'RUNNING';
    document.getElementById('btn-resume-mission').disabled = !motionReady() || m.state !== 'PAUSED' || mode !== 'AUTO' || estopActive || !nav2Ready || !poseValid;
    // Geofence
    const gf = data.geofence;
    geofencePolygon = gf.enabled ? gf.polygon : [];
    gfState.textContent = interactionMode === 'CREATE_GF' ? `DRAFT (${tempPolygon.length} pts)` :
        (gf.enabled ? `ARMED (${gf.vertices} pts)` : 'DISABLED');
    updateGeofenceViews(interactionMode === 'CREATE_GF' ? tempPolygon : geofencePolygon);
}

// Map Click Handler
function onMapClick(x, y, z) {
    if (![x, y].every(Number.isFinite)) return;
    if (interactionMode === "ADD_WP") {
        sendCommand({
            action: "add_waypoint",
            x: x, y: y, z: robotPose.z
        });
    } else if (interactionMode === "SET_GOAL") {
        if (!sendCommand({
            action: "nav_goal",
            x: x, y: y, z: robotPose.z
        })) return;
        interactionMode = "NONE";
        document.getElementById('btn-set-goal').textContent = "SET SINGLE GOAL";
    } else if (interactionMode === "CREATE_GF") {
        tempPolygon.push({x: x, y: y});
        updateGeofenceViews(tempPolygon);
        gfState.textContent = `DRAFT (${tempPolygon.length} pts)`;
    }
}

// Buttons
document.getElementById('btn-add-wp').addEventListener('click', () => {
    interactionMode = interactionMode === "ADD_WP" ? "NONE" : "ADD_WP";
    document.getElementById('btn-add-wp').textContent = interactionMode === "ADD_WP" ? "CLICK MAP TO ADD WP" : "ADD WAYPOINT";
});

document.getElementById('btn-set-goal').addEventListener('click', () => {
    if (mode !== "AUTO") {
        alert("Must be in AUTO mode to set goals");
        return;
    }
    interactionMode = interactionMode === "SET_GOAL" ? "NONE" : "SET_GOAL";
    document.getElementById('btn-set-goal').textContent = interactionMode === "SET_GOAL" ? "CLICK MAP FOR GOAL" : "SET SINGLE GOAL";
});

document.getElementById('btn-geofence').addEventListener('click', () => {
    interactionMode = "CREATE_GF";
    tempPolygon = [];
    updateGeofenceViews(tempPolygon);
    document.getElementById('btn-geofence').style.display = "none";
    document.getElementById('btn-finish-gf').style.display = "inline-block";
});

document.getElementById('btn-finish-gf').addEventListener('click', () => {
    if (tempPolygon.length >= 3) {
        if (!sendCommand({
            action: "set_geofence",
            polygon: tempPolygon
        })) return;
    } else {
        showCommandStatus('Geofence needs at least 3 points.');
        return;
    }
    interactionMode = "NONE";
    document.getElementById('btn-geofence').style.display = "inline-block";
    document.getElementById('btn-finish-gf').style.display = "none";
});

document.getElementById('btn-clear-gf').addEventListener('click', () => {
    sendCommand({action: "clear_geofence"});
});

document.getElementById('btn-write-mission').addEventListener('click', () => {
    sendCommand({action: "write_mission"});
});

document.getElementById('btn-start-mission').addEventListener('click', () => {
    const mode = document.getElementById('patrol-mode').value;
    const count = document.getElementById('patrol-count');
    if (mode === 'count' && (!count.value || !count.checkValidity())) {
        showCommandStatus('Enter 1–10000 total cycles.'); return;
    }
    sendCommand({action: "start_mission", repeat: mode === 'continuous' ? mode : mode === 'count' ? Number(count.value) : 1});
});

document.getElementById('btn-pause-mission').addEventListener('click', () => sendCommand({action:'pause_mission'}));
document.getElementById('btn-resume-mission').addEventListener('click', () => sendCommand({action:'resume_mission'}));
document.getElementById('btn-cancel-mission').addEventListener('click', () => {
    sendCommand({action: "cancel_mission"});
    document.getElementById('btn-start-mission').disabled = true;
});

document.getElementById('btn-clear-mission').addEventListener('click', () => {
    if(confirm("Clear entire mission?")) {
        sendCommand({action: "clear_mission"});
        document.getElementById('btn-start-mission').disabled = true;
        document.getElementById('btn-pause-mission').disabled = true;
        document.getElementById('btn-resume-mission').disabled = true;
    }
});

btnEstop.addEventListener('click', () => sendCommand({action: "estop"}));
btnClearEstop.addEventListener('click', () => sendCommand({action: "clear_estop"}));
btnManual.addEventListener('click', () => sendCommand({action: "set_mode", mode: "MANUAL"}));
btnAuto.addEventListener('click', () => sendCommand({action: "set_mode", mode: "AUTO"}));

// Waypoint Table
function renderWaypointTable() {
    const signature = JSON.stringify([waypoints, missionIsRunning]);
    if (signature === waypointTableSignature) return;
    // Telemetry arrives several times a second. Preserve an in-progress edit.
    if (!missionIsRunning && wpList.contains(document.activeElement)) return;
    waypointTableSignature = signature;
    wpList.innerHTML = '';
    waypoints.forEach((wp, index) => {
        const tr = document.createElement('tr');

        // ID
        let td = document.createElement('td');
        td.textContent = wp.id;
        tr.appendChild(td);

        // X
        td = document.createElement('td');
        td.innerHTML = `<input type="number" step="0.1" value="${wp.x.toFixed(2)}" onchange="updateWp(${wp.id}, 'x', this.value)">`;
        tr.appendChild(td);

        // Y
        td = document.createElement('td');
        td.innerHTML = `<input type="number" step="0.1" value="${wp.y.toFixed(2)}" onchange="updateWp(${wp.id}, 'y', this.value)">`;
        tr.appendChild(td);

        // Z
        td = document.createElement('td');
        td.innerHTML = `<input type="number" step="0.1" value="${wp.z.toFixed(2)}" onchange="updateWp(${wp.id}, 'z', this.value)">`;
        tr.appendChild(td);

        // Status
        td = document.createElement('td');
        td.textContent = wp.status;
        tr.appendChild(td);

        // Actions
        td = document.createElement('td');
        td.innerHTML = `
            <button onclick="reorderWp(${wp.id}, 'up')">↑</button>
            <button onclick="reorderWp(${wp.id}, 'down')">↓</button>
            <button onclick="deleteWp(${wp.id})" style="color:red;">✕</button>
        `;
        tr.appendChild(td);

        wpList.appendChild(tr);
    });
    wpList.querySelectorAll('input, button').forEach(element => { element.disabled = missionIsRunning; });
}

window.updateWp = function(id, field, val) {
    let wp = waypoints.find(w => w.id === id);
    if(!wp) return;

    let numVal = parseFloat(val);
    if (!Number.isFinite(numVal)) {
        showCommandStatus('Waypoint coordinates and heading must be finite numbers.');
        waypointTableSignature = null;
        return;
    }
    if(field === 'yaw') {
        numVal = numVal * Math.PI / 180.0;
    }

    sendCommand({
        action: "update_waypoint",
        id: id,
        x: field === 'x' ? numVal : wp.x,
        y: field === 'y' ? numVal : wp.y,
        z: field === 'z' ? numVal : wp.z,
        yaw: field === 'yaw' ? numVal : wp.yaw
    });
};

window.reorderWp = function(id, direction) {
    sendCommand({action: "reorder_waypoint", id: id, direction: direction});
};

window.deleteWp = function(id) {
    sendCommand({action: "delete_waypoint", id: id});
};


// Joystick Logic (same as before)
const joyZone = document.getElementById('joystick-zone');
const joyKnob = document.getElementById('joystick-knob');
let isDraggingJoy = false;
const maxLinearSpeed = 1.0;
const maxAngularSpeed = 1.5;

function releaseHardwareJoystick() {
    if (!hardwareOperator || (!isDraggingJoy && !joyTimer)) return;
    isDraggingJoy = false;
    clearInterval(joyTimer);
    joyTimer = null;
    joyCmd = {x: 0, z: 0};
    joyKnob.style.top = joyKnob.style.left = '50px';
    sendCommand({action:'estop'});
}
window.addEventListener('blur', releaseHardwareJoystick);
joyKnob.addEventListener('mousedown', () => {
    isDraggingJoy = !hardwareOperator || (motionReady() && latestTelemetry.mode === 'MANUAL');
});
document.addEventListener('mouseup', () => {
    if (isDraggingJoy) {
        isDraggingJoy = false;
        joyKnob.style.top = '50px';
        joyKnob.style.left = '50px';
        sendJoyCmd(0, 0);
    }
});
document.addEventListener('mousemove', (e) => {
    if (!isDraggingJoy) return;

    const rect = joyZone.getBoundingClientRect();
    const centerX = rect.left + 75;
    const centerY = rect.top + 75;

    let dx = e.clientX - centerX;
    let dy = e.clientY - centerY;

    const maxRadius = 50;
    const dist = Math.sqrt(dx*dx + dy*dy);

    if (dist > maxRadius) {
        dx = dx * maxRadius / dist;
        dy = dy * maxRadius / dist;
    }

    joyKnob.style.left = (50 + dx) + 'px';
    joyKnob.style.top = (50 + dy) + 'px';

    const normalizedY = -dy / maxRadius; // Forward is positive
    const normalizedX = -dx / maxRadius; // Left is positive angular.z

    const linear_x = normalizedY * maxLinearSpeed;
    const angular_z = normalizedX * maxAngularSpeed;

    sendJoyCmd(linear_x, angular_z);
});

let joyCmd = {x: 0, z: 0};
let joyTimer = null;

function sendJoyCmd(x, z) {
    joyCmd.x = x;
    joyCmd.z = z;

    if(Math.abs(x) < 0.1) joyCmd.x = 0;
    if(Math.abs(z) < 0.1) joyCmd.z = 0;

    if(joyCmd.x === 0 && joyCmd.z === 0) {
        if(joyTimer) { clearInterval(joyTimer); joyTimer = null; }
        sendCommand({action: "joystick", linear_x: 0, angular_z: 0});
    } else {
        if(!joyTimer) {
            joyTimer = setInterval(() => {
                sendCommand({action: "joystick", linear_x: joyCmd.x, angular_z: joyCmd.z});
            }, 100);
        }
    }
}
