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
                    if (now-lastRenewSentAt >= 750 && !sendCommand({action:'renew_control'}))
                        closeSession('Control renewal could not be sent');
                }, 250);""")
    source = replace_once(source,
        "                if (!data.success) ws.close();",
        "                if (!data.success) closeSession('Control renewal rejected');")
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
    return source


def patch_viewer(source):
    return replace_once(source,
        """        requestAnimationFrame(this.animate);
        this.controls.update();""",
        """        requestAnimationFrame(this.animate);
        // Do not spend GPU/CPU time rendering the hidden 3D tab.
        if (document.hidden || !this.container.clientWidth || !this.container.clientHeight) return;
        this.controls.update();""")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("install", type=Path)
    args = parser.parse_args()
    root = args.install
    servers = list(root.glob("lib/python*/site-packages/niihan_dashboard/dashboard_node.py"))
    if len(servers) != 1:
        raise RuntimeError(f"Expected one installed dashboard server, found {servers}")
    web = root / "share/niihan_dashboard/web/js"
    changes = [(servers[0], patch_server), (web / "dashboard.js", patch_browser),
               (web / "viewer3d.js", patch_viewer)]
    # Validate every transformation before writing any file.
    patched = [(path, transform(path.read_text(encoding="utf-8"))) for path, transform in changes]
    compile(patched[0][1], str(servers[0]), "exec")
    for path, content in patched:
        path.write_text(content, encoding="utf-8")
        print(f"Simulation overlay: {path}")


if __name__ == "__main__":
    main()
