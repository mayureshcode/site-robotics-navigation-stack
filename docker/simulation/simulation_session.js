// Simulation browser transport. Control and telemetry never wait for a preview.
function decodeGrid(packet) {
    if (!('cells_i8' in packet)) return packet; // legacy API / explicit get_map
    const n = packet.width * packet.height;
    if (!Number.isSafeInteger(n) || n < 1 || n > 4000000 ||
        typeof packet.cells_i8 !== 'string' || packet.cells_i8.length !== 4 * Math.ceil(n / 3))
        throw new Error('Invalid grid size');
    const binary = atob(packet.cells_i8);
    if (binary.length !== n) throw new Error('Truncated grid');
    const cells = new Int8Array(n);
    for (let i = 0; i < n; i++) cells[i] = binary.charCodeAt(i);
    delete packet.cells_i8;
    packet.data = cells;
    return packet;
}

function stopLocalControl() {
    ownsControl = false;
    pendingRenew = null;
    clearInterval(renewTimer);
    cancelConfirmation();
    clearInterval(joyTimer);
    joyTimer = null;
    isDraggingJoy = false;
    joyCmd = {x: 0, z: 0};
    joyKnob.style.top = joyKnob.style.left = '50px';
    interactionMode = 'NONE';
    tempPolygon = [];
    document.getElementById('btn-start-mission').disabled = true;
    document.getElementById('btn-resume-mission').disabled = true;
    document.getElementById('btn-set-goal').textContent = 'SET SINGLE GOAL';
    document.getElementById('btn-add-wp').textContent = 'ADD WAYPOINT';
    document.getElementById('btn-geofence').style.display = 'inline-block';
    document.getElementById('btn-finish-gf').style.display = 'none';
}

function openPreview(url, principal, token, owner) {
    const preview = new WebSocket(url);
    let accepted = false;
    const deadline = setTimeout(() => { if (!accepted) preview.close(); }, 7000);
    preview.onopen = () => {
        if (ws !== owner || owner.readyState !== WebSocket.OPEN) { preview.close(); return; }
        preview.send(JSON.stringify({action:'authenticate', principal, token, stream:'sim-preview-v1'}));
        token = '';
    };
    preview.onmessage = event => {
        if (ws !== owner || !authenticated || owner.readyState !== WebSocket.OPEN) return;
        try {
            const frame = JSON.parse(event.data);
            if (!accepted) {
                accepted = frame.type === 'authentication' && frame.success === true &&
                    frame.stream === 'sim-preview-v1' && frame.clock_type === 'simulation';
                if (!accepted) preview.close();
                else clearTimeout(deadline);
                return;
            }
            if (document.hidden) return;
            if (frame.type === 'camera') {
                if (frame.frame_fresh === false) {
                    camStream.removeAttribute('src');
                    camStream.alt = 'Camera frame stale';
                    return;
                }
                camStream.alt = 'Forward camera live';
                camStream.src = 'data:image/jpeg;base64,' + frame.image;
            } else if (viewer3d && frame.type === 'robot_model') {
                viewer3d.updateRobotModel(frame);
            } else if (viewer3d && frame.type === 'joint_states') {
                viewer3d.updateJointStates(frame.positions);
            } else if (viewer3d && frame.type === 'pointcloud' &&
                       document.getElementById('view-3d').classList.contains('active')) {
                viewer3d.updatePointCloud(frame.data);
                if (frame.pose) viewer3d.updateRobotPose(frame.pose.x,frame.pose.y,frame.pose.z,
                    frame.pose.yaw,frame.pose.roll,frame.pose.pitch);
                document.getElementById('map-status-3d').textContent =
                    '3D CLOUD ' + frame.stamp.toFixed(2) + ' s';
            }
        } catch (error) {
            console.warn('Preview unavailable', error.name);
            preview.close();
        }
    };
    preview.onclose = () => {
        token = '';
        clearTimeout(deadline);
        if (ws !== owner || !authenticated) return;
        camStream.removeAttribute('src');
        camStream.alt = 'Preview offline. 2D map available.';
        document.getElementById('map-status-3d').textContent = '3D PREVIEW OFFLINE';
        document.querySelector('[data-target="view-2d"]').click();
    };
    return preview;
}
