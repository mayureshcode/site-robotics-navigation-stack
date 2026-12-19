#!/usr/bin/env python3
"""Apply a checked, simulation-image-only dashboard transport overlay.

The normal ROS source tree and hardware image are deliberately untouched.
Fail the image build if upstream code no longer matches the reviewed anchors.
"""
import argparse
from pathlib import Path


def replace_once(source, before, after):
    count = source.count(before)
    if count != 1:
        raise RuntimeError(f"Dashboard overlay expected one anchor, found {count}: {before[:100]!r}")
    return source.replace(before, after, 1)


def patch_server(source):
    source = replace_once(source,
        "import websockets",
        "import websockets\nfrom niihan_dashboard.simulation_streams import CONTROL, PREVIEW, serve_stream")
    source = replace_once(source,
        '            await safe_send(json.dumps({"type": "authentication", "success": True, "role": role}))',
        """            stream = auth.get("stream")
            auth.clear()
            await safe_send(json.dumps({"type": "authentication", "success": True, "role": role,
                                        "stream": stream if stream in (CONTROL, PREVIEW) else None}))""")
    source = replace_once(source,
        "        # Run tasks and cancel the other if one finishes",
        """        if self.security and stream in (CONTROL, PREVIEW):
            return await serve_stream(self, websocket, stream, connection, receive_commands, envelope)

        # Legacy clients retain the original, combined stream.""")
    source = replace_once(source,
        "max_queue=8, ping_interval=10, ping_timeout=10",
        "max_queue=8, compression=None, ping_interval=10, ping_timeout=10")

    source = replace_once(source,
        "await websocket.send(json.dumps(payload))",
        "await websocket.send(json.dumps(payload, separators=(',', ':')))\n"
        "                # Let pending command handlers run between messages.\n"
        "                await asyncio.sleep(0)")
    source = replace_once(source,
        "            last_capture_gen = -1\n            while True:",
        "            last_capture_gen = -1\n"
        "            next_cloud_at = next_camera_at = 0.0\n"
        "            while True:")
    source = replace_once(source, """                        generation, map_json = self.ros_node.get_map_snapshot()
                        if map_json and generation != last_map_generation:
                            await safe_send(map_json)
                            last_map_generation = generation

                        if self.ros_node.pointcloud_data and self.ros_node.pc_generation != last_pc_gen:
                            pc_str = self.ros_node.get_pointcloud_json()
                            await safe_send(pc_str)
                            last_pc_gen = self.ros_node.pc_generation

                        generation, cam_msg = self.ros_node.get_camera_snapshot()
                        if cam_msg and generation != last_img_gen:
                            await safe_send(cam_msg)
                            last_img_gen = generation

                        capture_generation, capture = self.ros_node.get_capture_snapshot()
                        if capture and capture_generation != last_capture_gen:
                            await safe_send(capture)
                            last_capture_gen = capture_generation""",
        """                        # Avoid rebuilding a 360,000-cell JSON grid while it is unchanged.
                        # The getters still take the original ROS node lock.
                        if self.ros_node.map_generation != last_map_generation:
                            generation, map_json = self.ros_node.get_map_snapshot()
                            if map_json:
                                await safe_send(map_json)
                                last_map_generation = generation

                        # Explicit captures remain independent of preview throttling.
                        if self.ros_node.capture_generation != last_capture_gen:
                            capture_generation, capture = self.ros_node.get_capture_snapshot()
                            if capture:
                                await safe_send(capture)
                                last_capture_gen = capture_generation

                        # Send at most two preview frames per second per stream,
                        # using wall time, never fake freshness or queue old frames.
                        now = asyncio.get_running_loop().time()
                        if (now >= next_cloud_at and self.ros_node.pointcloud_data
                                and self.ros_node.pc_generation != last_pc_gen):
                            generation = self.ros_node.pc_generation
                            pc_str = self.ros_node.get_pointcloud_json()
                            await safe_send(pc_str)
                            last_pc_gen = generation
                            next_cloud_at = asyncio.get_running_loop().time() + .5

                        if (now >= next_camera_at
                                and self.ros_node.image_generation != last_img_gen):
                            generation, cam_msg = self.ros_node.get_camera_snapshot()
                            if cam_msg:
                                await safe_send(cam_msg)
                                last_img_gen = generation
                                next_camera_at = asyncio.get_running_loop().time() + .5""")
    # Surface unexpected task failures without exposing command data or secrets.
    source = replace_once(source,
        "            await asyncio.wait([t1, t2], return_when=asyncio.FIRST_COMPLETED)",
        """            done, _ = await asyncio.wait([t1, t2], return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                if not task.cancelled() and task.exception() is not None:
                    self.ros_node.get_logger().error(
                        "Simulation dashboard task failed: " + type(task.exception()).__name__)
                    self.stop_owner(connection)
                    await websocket.close(code=1011, reason="Dashboard task failed")""")
    return source


def patch_browser(source):
    source = replace_once(source,
        "let nav2Ready = false;",
        """let nav2Ready = false;
let lastRenewSentAt = -Infinity;
let disconnectReason = '';
let confirmationPanel = null;""")
    source = replace_once(source,
        "        if (confirm('Approve the displayed map and operating boundary?')) sendCommand({action:'confirm_map_policy'});",
        "        requestConfirmation('Approve the displayed map and operating boundary?', {action:'confirm_map_policy'});")
    source = replace_once(source,
        "        if (confirm('Reset simulation motion guard while stationary and clear of obstacles?')) sendCommand({action:'reset_simulation_guard'});",
        "        requestConfirmation('Reset simulation motion guard while stationary and clear of obstacles?', {action:'reset_simulation_guard'});")
    source = replace_once(source,
        "function sendCommand(command) {",
        """// Native confirm()/alert() can suspend WebSocket processing and lease renewal.
function cancelConfirmation() {
    if (confirmationPanel) confirmationPanel.remove();
    confirmationPanel = null;
}

function mapReadinessError() {
    if (!latestTelemetry?.map_id) return 'Waiting for a verified active map from SLAM.';
    if (!mapData?.map_id) return 'Waiting for a valid visual map.';
    if (mapData.map_id !== latestTelemetry.map_id) return 'Visual map and active map identities differ.';
    const age = performance.now() - lastTelemetryAt;
    if (age > 1000) return 'Telemetry stale (' + Math.round(age) + ' ms); wait for a fresh update.';
    return null;
}

function requestConfirmation(message, command) {
    cancelConfirmation();
    if (!authenticated || !simulationOperator || !ownsControl || !ws || ws.readyState !== WebSocket.OPEN) {
        showCommandStatus('Acquire exclusive control first.'); return;
    }
    const problem = mapReadinessError();
    if (problem) { showCommandStatus(problem); return; }
    const connection = ws, mapId = latestTelemetry.map_id;
    const boundary = geofenceSignature;
    const expires = performance.now() + 15000;
    const panel = document.createElement('section');
    panel.style.cssText = 'padding:10px;background:#3a3020;color:white;display:flex;gap:12px;align-items:center;flex-wrap:wrap';
    const question = document.createElement('span');
    question.textContent = message;
    const yes = document.createElement('button');
    yes.textContent = 'Confirm';
    const no = document.createElement('button');
    no.textContent = 'Cancel';
    panel.append(question, yes, no);
    confirmationPanel = panel;
    document.body.prepend(panel);
    no.onclick = cancelConfirmation;
    yes.onclick = () => {
        if (confirmationPanel !== panel) return;
        cancelConfirmation();
        if (ws !== connection || !ownsControl || !authenticated ||
            latestTelemetry?.map_id !== mapId || mapData?.map_id !== mapId ||
            geofenceSignature !== boundary || performance.now() > expires) {
            showCommandStatus('Confirmation expired or map/control changed. Review and try again.');
            return;
        }
        sendCommand(command); // Original map, ownership and motion gates still apply.
    };
    setTimeout(() => {
        if (confirmationPanel === panel) {
            cancelConfirmation();
            showCommandStatus('Confirmation expired. Review and try again.');
        }
    }, 15000);
}

function closeSession(reason) {
    disconnectReason = reason;
    cancelConfirmation();
    if (ws && ws.readyState === WebSocket.OPEN) ws.close();
}

function sendCommand(command) {""")
    source = replace_once(source,
        """    if (mapActions.includes(action) && (!latestTelemetry?.map_id || mapData?.map_id !== latestTelemetry.map_id || performance.now()-lastTelemetryAt > 1000)) {
        showCommandStatus('Wait for a fresh matching visual map.'); return false;
    }""",
        """    if (mapActions.includes(action)) {
        const problem = mapReadinessError();
        if (problem) { showCommandStatus(problem); return false; }
    }""")
    source = replace_once(source,
        "    if (action === 'renew_control') pendingRenew = request_id;",
        "    if (action === 'renew_control') { pendingRenew = request_id; lastRenewSentAt = performance.now(); }")
    source = replace_once(source,
        "t.slam?.simulation === true && mapData?.map_id === t.map_id",
        "t.slam?.simulation === true && Boolean(t.map_id) && mapData?.map_id === t.map_id")
    source = replace_once(source,
        "function connectWebSocket(token, principal) {",
        "function connectWebSocket(token, principal) {\n    disconnectReason = '';\n    lastTelemetryAt = -Infinity;")
    source = replace_once(source,
        "    ws.onclose = () => {",
        "    ws.onclose = (event) => {\n        cancelConfirmation();")
    source = replace_once(source,
        "        document.getElementById('secure-state').textContent = 'Disconnected — reconnect manually';",
        """        const reason = disconnectReason || event.reason || ('WebSocket closed (' + event.code + ')');
        document.getElementById('secure-state').textContent = 'Disconnected — ' + reason + ' — reconnect manually';
        showCommandStatus(reason);""")
    source = replace_once(source,
        """                renewTimer = setInterval(() => {
                    if (pendingRenew || performance.now()-lastTelemetryAt > 1500) { ws.close(); return; }
                    sendCommand({action:'renew_control'});
                }, 1000);""",
        """                lastRenewSentAt = performance.now();
                renewTimer = setInterval(() => {
                    const now = performance.now();
                    if (now-lastTelemetryAt > 1500) { closeSession('Telemetry watchdog expired'); return; }
                    if (pendingRenew) {
                        if (now-lastRenewSentAt >= 1000) closeSession('Control renewal not acknowledged');
                        return;
                    }
                    // Renew earlier, without extending the acknowledgement deadline
                    // or ever resending a pending command.
                    if (now-lastRenewSentAt >= 500 && !sendCommand({action:'renew_control'}))
                        closeSession('Control renewal could not be sent');
                }, 250);""")
    source = replace_once(source,
        "                if (!data.success) ws.close();",
        """                if (!data.success) {
                    if (data.message !== 'No active lease') {
                        closeSession('Control renewal rejected');
                        return;
                    }
                    stopLocalControl();
                    document.getElementById('secure-state').textContent = 'READ ONLY | Control lease lost';
                    showCommandStatus('Control lease lost. Review the guard before acquiring control again.');
                }""")
    source = replace_once(source,
        "                ownsControl = false; clearInterval(renewTimer); ws.close();",
        "                ownsControl = false; clearInterval(renewTimer); closeSession('Control released');")
    source = replace_once(source,
        "            if (latestTelemetry && latestTelemetry.map_id !== data.map_id) {",
        "            if (latestTelemetry && latestTelemetry.map_id !== data.map_id) {\n                cancelConfirmation();")
    source = replace_once(source,
        """            mapData = data;
            const valid = viewer2d && viewer2d.updateMap(mapData);""",
        """            const valid = viewer2d && viewer2d.updateMap(data);
            mapData = valid ? data : null;
            if (!valid) cancelConfirmation();""")
    source = replace_once(source,
        '        alert("Must be in AUTO mode to set goals");',
        "        showCommandStatus('Must be in AUTO mode to set goals.');")
    source = replace_once(source,
        """    if(confirm("Clear entire mission?")) {
        sendCommand({action: "clear_mission"});
        document.getElementById('btn-start-mission').disabled = true;
        document.getElementById('btn-pause-mission').disabled = true;
        document.getElementById('btn-resume-mission').disabled = true;
    }""",
        """    requestConfirmation('Clear entire mission?', {action: 'clear_mission'});""")
    return session_transport(source)


def session_transport(source):
    helper = Path(__file__).with_name("simulation_session.js").read_text(encoding="utf-8")
    source = replace_once(source, "let ws = null;", helper + "\nlet ws = null;")
    source = replace_once(source, "    document.body.prepend(panel);\n    document.getElementById('secure-connect').onclick = () => {",
        """    document.body.prepend(panel);
    const previewOption = document.createElement('label');
    previewOption.innerHTML = '<input type="checkbox" id="sim-previews" checked> Camera and 3D';
    panel.insertBefore(previewOption, document.getElementById('secure-state'));
    const logOut = document.createElement('button');
    logOut.textContent = 'Disconnect';
    logOut.onclick = () => { if (ws) closeSession('Signed out'); };
    panel.insertBefore(logOut, previewOption);
    document.getElementById('secure-connect').onclick = () => {""")
    source = replace_once(source,
        "    const action = command.action;",
        """    const action = command.action;
    if (action === 'acquire_control' && (ownsControl || !latestTelemetry ||
            performance.now() - lastTelemetryAt > 1000)) {
        showCommandStatus(ownsControl ? 'Control already owned.' : 'Wait for live telemetry before acquiring control.');
        return false;
    }""")
    source = replace_once(source, "    disconnectReason = reason;",
        """    disconnectReason = reason;
    stopLocalControl();""")
    source = replace_once(source, "    ws.onopen = () => {",
        """    const session = ws;
    const previews = document.getElementById('sim-previews');
    previews.disabled = true;
    let preview = null;
    const deadline = setTimeout(() => {
        if (ws === session && !authenticated) closeSession('Authentication timed out');
    }, 8000);
    ws.onopen = () => {
        if (ws !== session) { session.close(); return; }""")
    source = replace_once(source,
        """        ws.send(JSON.stringify({action:'authenticate',principal,token}));
        token = '';""",
        """        ws.send(JSON.stringify({action:'authenticate',principal,token,stream:'sim-control-v1'}));""")
    source = replace_once(source, "    ws.onclose = (event) => {",
        """    ws.onclose = (event) => {
        token = '';
        clearTimeout(deadline);
        if (preview) preview.close();
        if (ws !== session) return;
        previews.disabled = false;
        stopLocalControl();""")
    source = replace_once(source,
        "        const data = JSON.parse(event.data);",
        """        if (ws !== session || session.readyState !== WebSocket.OPEN) return;
        let data;
        try { data = JSON.parse(event.data); }
        catch { closeSession('Invalid dashboard message'); return; }""")
    source = replace_once(source, "            if (!authenticated) ws.close();",
        """            clearTimeout(deadline);
            if (!authenticated || data.stream !== 'sim-control-v1') {
                token = '';
                closeSession('Authentication or simulation version mismatch');
                return;
            }
            document.querySelector('[data-target="view-2d"]').click();
            if (previews.checked) {
                try { preview = openPreview(session.url, principal, token, session); }
                catch { camStream.alt = 'Preview unavailable'; }
            } else {
                camStream.alt = 'Preview disabled';
                document.getElementById('map-status-3d').textContent = '3D PREVIEW DISABLED';
            }
            token = '';""")
    source = replace_once(source, "                ownsControl = false; clearInterval(renewTimer); closeSession('Control released');",
        """                if (data.success) {
                    stopLocalControl();
                    document.getElementById('secure-state').textContent = 'READ ONLY | Control released';
                } else closeSession('Control release not confirmed');""")
    source = replace_once(source,
        "            const valid = viewer2d && viewer2d.updateMap(data);",
        """            let valid = false;
            try { valid = viewer2d && viewer2d.updateMap(decodeGrid(data)); }
            catch { mapData = null; closeSession('Invalid visual map'); return; }""")
    source = replace_once(source, "    if (ws && ws.readyState === WebSocket.OPEN) ws.close();",
        """    if (ws && ws.readyState < WebSocket.CLOSING) ws.close(4000, reason);""")
    source = replace_once(source, "                    if (now-lastTelemetryAt > 1500) { closeSession('Telemetry watchdog expired'); return; }",
        """                    if (now-lastTelemetryAt > 1500) {
                        closeSession('Telemetry gap ' + Math.round(now-lastTelemetryAt) + ' ms'); return;
                    }""")
    source = replace_once(source, "                        if (now-lastRenewSentAt >= 1000) closeSession('Control renewal not acknowledged');",
        """                        if (now-lastRenewSentAt >= 1000)
                            closeSession('Control acknowledgement timeout after ' + Math.round(now-lastRenewSentAt) + ' ms');""")
    return source


def patch_viewer(source):
    return replace_once(source,
        """        requestAnimationFrame(this.animate);
        this.controls.update();""",
        """        requestAnimationFrame(this.animate);
        // Do not spend GPU/CPU time rendering the hidden 3D tab.
        if (document.hidden || !this.container.clientWidth || !this.container.clientHeight) return;
        this.controls.update();""")


def patch_intent(source):
    start = source.index('    def _update_pose_from_tf(self):')
    end = source.index('    @synchronized', start)
    pose = source[start:end]
    pose = replace_once(pose, 'now = self.get_clock().now().nanoseconds / 1e9',
        '''now_ns = self.get_clock().now().nanoseconds
        now = now_ns / 1e9
        self._sim_pose_failure = "invalid_pose"''')
    pose = replace_once(pose, 'age = now - stamp',
        '''stamp_ns = transform.header.stamp.sec * 1000000000 + transform.header.stamp.nanosec
            age = (now_ns - stamp_ns) / 1e9''')
    pose = replace_once(pose, "localization['health'] = 'STALE'",
        """localization['health'] = 'STALE'
                cause = ('clock_reset' if clock_reset else 'invalid_stamp' if now <= 0 or stamp <= 0
                         else 'old_tf' if age > self.pose_max_age else 'future_tf'
                         if age < -self.pose_future_tolerance else 'frozen_tf')
                self._sim_pose_failure = f"{cause} age_ns={now_ns-stamp_ns}" """.rstrip())
    pose = replace_once(pose, 'localization["health"]="POSE_DISCONTINUITY"',
        '''localization["health"]="POSE_DISCONTINUITY"
                    self._sim_pose_failure = "pose_discontinuity"''')
    pose = replace_once(pose, 'except Exception:',
        '''except Exception as exc:
            self._sim_pose_failure = "pose_exception_" + type(exc).__name__''')
    source = source[:start] + pose + source[end:]
    stop = "self._trigger_estop('Localization unavailable or stale. Navigation stopped.')"
    source = replace_once(source, stop, stop + """
                if self.timing_diagnostics:
                    self.get_logger().warning("simulation_pose_stop " + getattr(self, "_sim_pose_failure", "unknown"))""")
    # Pending actions have no accepted Nav2 goal and cannot supply commands.
    return replace_once(source,
        'auto=(self.safety_manager.mode=="AUTO" and op is not None and not any(',
        'auto=(self.safety_manager.mode=="AUTO" and op is not None and '
        'op.get("handle") is not None and not any(')


def patch_gateway(source):
    # Subtract integer nanoseconds before converting the interval. At the
    # inclusive -100 ms boundary, subtracting float seconds can round below it.
    old = """            stamp=tf.header.stamp.sec+tf.header.stamp.nanosec/1e9
            age=self.get_clock().now().nanoseconds/1e9-stamp"""
    if source.count(old) != 2:
        raise RuntimeError("Expected both spatial and guard TF checks")
    source = source.replace(old, """            stamp=tf.header.stamp.sec*1000000000+tf.header.stamp.nanosec
            age=(self.get_clock().now().nanoseconds-stamp)/1e9""")
    source = replace_once(source, '        if now-self.permission_time>self.limits["health"]:self.state.permitted=False',
        '''        was_latched = self.guard.latched
        received_before_checks = self.state.received
        timeout_detail = None
        if now-self.permission_time>self.limits["health"]:self.state.permitted=False''')
    source = replace_once(source, '                self.guard.trip("protected_command_timeout")',
        '''                if not was_latched:
                    cause = "command_gap"
                    if not self.lease_ok or now-self.lease_time>self.limits["lease"]:
                        cause = "lease_unavailable"
                    elif max_linear==0 and max_angular==0:
                        cause = "spatial_inhibit"
                    elif not math.isfinite(received_before_checks):
                        cause = "no_valid_command"
                    timeout_detail = (
                        f"protected_command_timeout cause={cause} "
                        f"command_age_s={now-received_before_checks:.3f} "
                        f"tick_gap_s={now-self.last_tick:.3f} "
                        f"intent_duration_s={now-self.intent_since:.3f} "
                        f"intent_heartbeat_age_s={now-self.intent_time:.3f} "
                        f"lease_age_s={now-self.lease_time:.3f} "
                        f"policy_age_s={now-self.policy_time:.3f} "
                        f"map_age_s={now-self.map_time:.3f}")
                self.guard.trip("protected_command_timeout")''')
    return replace_once(source, '        msg.angular.z=angular\n        self.pub.publish(msg)',
        '''        msg.angular.z=angular
        self.pub.publish(msg)
        if timeout_detail:
            self.get_logger().warning(timeout_detail)''')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("install", type=Path)
    args = parser.parse_args()
    root = args.install
    servers = list(root.glob("lib/python*/site-packages/niihan_dashboard/dashboard_node.py"))
    if len(servers) != 1:
        raise RuntimeError(f"Expected one installed dashboard server, found {servers}")
    web = root / "share/niihan_dashboard/web/js"
    changes = [(servers[0].with_name("ros_bridge.py"), patch_intent),
               (servers[0].parents[1] / "niihan_bringup/common_nodes.py", patch_gateway),
               (servers[0], patch_server), (web / "dashboard.js", patch_browser),
               (web / "viewer3d.js", patch_viewer)]
    # Validate every transformation before writing any file.
    patched = [(path, transform(path.read_text(encoding="utf-8"))) for path, transform in changes]
    transport = Path(__file__).with_name("simulation_streams.py")
    patched.append((servers[0].with_name(transport.name), transport.read_text(encoding="utf-8")))
    for path, content in patched:
        if path.suffix == ".py":
            compile(content, str(path), "exec")
    for path, content in patched:
        path.write_text(content, encoding="utf-8")
        print(f"Simulation overlay: {path}")


if __name__ == "__main__":
    main()
