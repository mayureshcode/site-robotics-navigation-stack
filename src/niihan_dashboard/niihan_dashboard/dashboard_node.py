import rclpy
import threading
import asyncio
import websockets
import http.server
import socketserver
import os
import json
import signal
import sys
import uuid
from std_srvs.srv import Trigger
from niihan_bringup import commissioning as pi
from pathlib import Path
from niihan_dashboard.industrial_api import ControlSession, envelope
from ament_index_python.packages import get_package_share_directory
from niihan_dashboard.ros_bridge import ROSBridgeNode

class ReusableTCPServer(socketserver.TCPServer):
    allow_reuse_address = True

class DashboardServer:
    def __init__(self):
        self.ros_node = None
        self.security = None

    def configure_security(self, bind_host):
        config = os.environ.get("NIIHAN_API_SECURITY_CONFIG")
        if bind_host not in ("127.0.0.1", "::1", "localhost"):
            raise ValueError("Dashboard must bind to loopback; use an authenticated TLS proxy")
        if config:
            state = os.environ.get("NIIHAN_API_STATE_DIR")
            if not state:
                raise ValueError("NIIHAN_API_STATE_DIR is required in secured mode")
            self.security = ControlSession(json.loads(Path(config).read_text()),
                                           Path(state) / "command-audit.sqlite")

    def stop_owner(self, connection):
        if self.security and self.security.release(connection):
            self.ros_node.process_command({"action": "estop"})

    def expire_owner(self):
        if self.security and self.security.expired():
            self.stop_owner(self.security.owner)

    async def lease_watchdog(self):
        # Separate from telemetry writes; if this process hangs, the gateway's
        # steady-clock heartbeat watchdog must independently inhibit motion.
        try:
            while True:
                self.expire_owner()
                active = self.security.owner is not None and self.security.owns(self.security.owner)
                self.ros_node.publish_api_permission(active)
                await asyncio.sleep(.1)
        finally:
            self.ros_node.publish_api_permission(False)

    async def hardware_request(self, cmd, connection):
        node = self.ros_node
        action = cmd['action']
        if (node.operating_mode != pi.PHYSICAL or not node.hardened
                or node.get_parameter('use_sim_time').value or not self.security.owns(connection)):
            return False, 'Active hardware operator required'
        if action == 'disarm_hardware':
            # Always assert stop, including when the gateway cannot answer.
            before = node._guard_received
            node.process_command({'action': 'estop'})
            deadline = asyncio.get_running_loop().time() + .8
            while asyncio.get_running_loop().time() < deadline:
                if (node._guard_received > before and node._guard_status.get('enabled') is False
                        and node._guard_status.get('state') == 'emergency_stopped'):
                    return True, 'Disarmed and stop latched'
                await asyncio.sleep(.02)
            return False, 'Stop asserted. Gateway did not confirm disarm.'
        ticket, reason = node.request_hardware(action, cmd.get('map_id'))
        if not ticket:
            return False, reason
        deadline = asyncio.get_running_loop().time() + .8
        while self.security.owns(connection) and asyncio.get_running_loop().time() < deadline:
            guard = node._guard_status
            result = guard.get('result') or {}
            if result.get('ticket') == ticket:
                confirmed = (guard.get('enabled') is (action == 'arm_hardware')
                             and guard.get('latched') is False)
                if result.get('ok') and confirmed:
                    return True, guard['state'].replace('_', ' ')
                return False, 'Request denied. Check guard, feedback and stationary state.'
            await asyncio.sleep(.02)
        node.process_command({'action': 'estop'})
        return False, 'Confirmation missing or lease lost. Stop asserted.'

    async def secured_command(self, cmd, principal, role, connection):
        if not isinstance(cmd, dict) or not isinstance(cmd.get("action"), str):
            return {"type": "command_response", "success": False, "message": "Invalid command"}
        action = cmd["action"]
        request_id = cmd.get("request_id")
        def response(ok, message, **fields):
            return {"type": "command_response", "action": action, "request_id": request_id,
                    "success": ok, "message": message, **fields}
        self.expire_owner()
        if action in ("get_map", "get_robot_info", "get_capture", "get_gps_alignment"):
            return dict(self.ros_node.process_command(cmd), request_id=request_id)
        if role != "operator":
            return response(False, "Operator role required")
        if self.ros_node.operating_mode == pi.PREVIEW and action != "estop":
            return response(False, "Hardware preview is read-only")
        # A stop is never delayed by audit IO or ownership checks.
        if action == "estop":
            stopped = self.ros_node.process_command({"action": "estop"})
        try:
            if not self.security.begin(principal, request_id, action):
                return response(False, "Duplicate request_id; inspect telemetry, do not replay")
            if action == "acquire_control":
                ok = self.security.acquire(connection)
                result = response(ok, "Control granted" if ok else "Another connection owns control")
            elif action == "renew_control":
                ok = self.security.owns(connection) and self.security.acquire(connection)
                result = response(ok, "Lease renewed" if ok else "No active lease")
            elif action == "release_control":
                ok = self.security.owns(connection)
                if ok:
                    self.stop_owner(connection)
                result = response(ok, "Control released; stop asserted" if ok else "No active lease")
            elif action == "estop":
                result = dict(stopped, request_id=request_id)
            elif not self.security.owns(connection):
                result = response(False, "Acquire and renew exclusive control first")
            elif action in pi.ACTIONS:
                result = response(*await self.hardware_request(cmd, connection))
            elif action == "reset_simulation_guard":
                node = self.ros_node
                # Fixed simulation service only. Physical requests use a separate channel.
                if (not node.hardened or not node.get_parameter("use_sim_time").value
                        or node.get_parameter("guard_status_topic").value != "/simulation_motion_gateway/guard_status"
                        or not node._policy_ready() or cmd.get("map_id") != node._active_map_id()
                        or node.safety_manager.estop_active or node._active_navigation is not None):
                    result = response(False, "Reset requires simulation, approved map, cleared stop and idle navigation")
                else:
                    client = node.create_client(Trigger, "/simulation_motion_gateway/reset_fault")
                    future = None
                    try:
                        if not client.service_is_ready():
                            result = response(False, "Simulation guard service unavailable")
                        else:
                            future = client.call_async(Trigger.Request())
                            deadline = asyncio.get_running_loop().time() + 0.8
                            while not future.done() and asyncio.get_running_loop().time() < deadline:
                                await asyncio.sleep(.02)
                            if not future.done() or not self.security.owns(connection):
                                node.process_command({"action": "estop"})
                                result = response(False, "Reset not confirmed; stop asserted")
                            else:
                                reply = future.result()
                                result = response(reply.success, reply.message)
                    finally:
                        if future is not None and not future.done():
                            future.cancel()
                        node.destroy_client(client)
            else:
                result = self.ros_node.process_command(cmd)
                result = dict(result, request_id=request_id) if result else response(True, "Command handled")
            self.security.finish(principal, request_id, result)
            return result
        except Exception:
            self.ros_node.process_command({"action": "estop"})
            self.security.release(connection)
            return response(False, "Command rejected; stop asserted (audit or command error)")

    async def ws_handler(self, websocket):
        ws_lock = asyncio.Lock()
        connection = uuid.uuid4().hex
        principal = role = None
        if self.security:
            try:
                auth = json.loads(await asyncio.wait_for(websocket.recv(), timeout=5))
                if not isinstance(auth, dict) or auth.get("action") != "authenticate":
                    raise ValueError("Authenticate first")
                principal = auth.get("principal")
                role = self.security.authenticate(principal, auth.get("token"))
                if role is None:
                    raise ValueError("Authentication failed")
            except (ValueError, TypeError, asyncio.TimeoutError, websockets.exceptions.ConnectionClosed):
                await websocket.close(code=1008, reason="Authentication required")
                return

        async def safe_send(msg):
            async with ws_lock:
                payload = json.loads(msg)
                node = self.ros_node
                if payload.get('type') == 'authentication':
                    payload['operating_mode'] = node.operating_mode
                payload = envelope(payload, node.get_clock().now().nanoseconds / 1e9,
                                   bool(node.get_parameter("use_sim_time").value))
                await websocket.send(json.dumps(payload))

        if self.security:
            await safe_send(json.dumps({"type": "authentication", "success": True, "role": role}))

        async def send_telemetry():
            last_map_generation = -1
            last_pc_gen = -1
            last_img_gen = -1
            last_model_gen = -1
            last_joints_gen = -1
            last_capture_gen = -1
            while True:
                if self.ros_node:
                    try:
                        self.expire_owner()
                        telemetry_str = self.ros_node.get_telemetry_json()
                        await safe_send(telemetry_str)

                        if self.ros_node.robot_model_json and self.ros_node.robot_model_generation != last_model_gen:
                            await safe_send(self.ros_node.robot_model_json)
                            last_model_gen = self.ros_node.robot_model_generation

                        if self.ros_node.joint_state_json and self.ros_node.joint_state_generation != last_joints_gen:
                            await safe_send(self.ros_node.joint_state_json)
                            last_joints_gen = self.ros_node.joint_state_generation

                        generation, map_json = self.ros_node.get_map_snapshot()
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
                            last_capture_gen = capture_generation

                    except websockets.exceptions.ConnectionClosed:
                        break
                await asyncio.sleep(0.1)

        async def receive_commands():
            try:
                async for message in websocket:
                    if self.ros_node:
                        try:
                            cmd = json.loads(message)
                            response = (await self.secured_command(cmd, principal, role, connection)
                                        if self.security else self.ros_node.process_command(cmd))
                            if response:
                                await safe_send(json.dumps(response))
                        except json.JSONDecodeError:
                            self.ros_node.get_logger().error("Malformed JSON command received")
                            await safe_send(json.dumps({"error": "Malformed JSON command"}))
                        except Exception as e:
                            self.ros_node.get_logger().error(f"Error processing command: {e}")
                            await safe_send(json.dumps({"error": "Command processing failed"}))
            except websockets.exceptions.ConnectionClosed:
                pass

        # Run tasks and cancel the other if one finishes
        t1 = asyncio.create_task(send_telemetry())
        t2 = asyncio.create_task(receive_commands())
        try:
            await asyncio.wait([t1, t2], return_when=asyncio.FIRST_COMPLETED)
        finally:
            self.stop_owner(connection)
            for task in (t1, t2):
                task.cancel()
            await asyncio.gather(t1, t2, return_exceptions=True)

# Global reference to httpd so we can shut it down
httpd_server = None

def serve_static(directory, port=8080, bind_host="127.0.0.1"):
    global httpd_server
    from functools import partial
    class DashboardStaticHandler(http.server.SimpleHTTPRequestHandler):
        def end_headers(self):
            self.send_header("Cache-Control", "no-store, max-age=0")
            super().end_headers()

    Handler = partial(DashboardStaticHandler, directory=directory)
    httpd_server = ReusableTCPServer((bind_host, port), Handler)
    with httpd_server:
        print(f"Serving at http://{bind_host}:{port}")
        httpd_server.serve_forever()

async def run_websocket_server(dashboard_server, stop_event, bind_host="127.0.0.1"):
    print(f"Starting WebSocket server on ws://{bind_host}:8081")
    watchdog = asyncio.create_task(dashboard_server.lease_watchdog()) if dashboard_server.security else None
    try:
        async with websockets.serve(dashboard_server.ws_handler, bind_host, 8081, max_size=262144, max_queue=8, ping_interval=10, ping_timeout=10):
            if watchdog:
                stopping = asyncio.create_task(stop_event.wait())
                done, pending = await asyncio.wait([watchdog, stopping], return_when=asyncio.FIRST_COMPLETED)
                for task in pending:
                    task.cancel()
                await asyncio.gather(*pending, return_exceptions=True)
                if watchdog in done:
                    watchdog.result()
            else:
                await stop_event.wait()
    finally:
        if watchdog:
            watchdog.cancel()
            await asyncio.gather(watchdog, return_exceptions=True)

def main(args=None):
    rclpy.init(args=args)
    ros_node = ROSBridgeNode()
    ros_node.declare_parameter("bind_host", "127.0.0.1")
    bind_host = ros_node.get_parameter("bind_host").value
    dashboard_server = DashboardServer()
    dashboard_server.ros_node = ros_node
    dashboard_server.configure_security(bind_host)
    if ros_node.operating_mode == pi.PHYSICAL and not dashboard_server.security:
        raise RuntimeError('Hardware commissioning requires authenticated API')
    if dashboard_server.security:
        from rclpy.parameter import Parameter
        results = ros_node.set_parameters([Parameter("require_health", value=True),
                                           Parameter("require_map_policy", value=True)])
        if not all(result.successful for result in results):
            raise RuntimeError("Cannot enable health gate")
        ros_node.process_command({"action": "estop"})
    ros_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    ros_thread.start()

    pkg_dir = get_package_share_directory('niihan_dashboard')
    web_dir = os.path.join(pkg_dir, 'web')
    http_thread = threading.Thread(target=serve_static, args=(web_dir, 8080, bind_host), daemon=True)
    http_thread.start()

    loop = asyncio.get_event_loop()
    stop_event = asyncio.Event()

    def shutdown_handler(signum, frame):
        print("Shutdown signal received...")
        if httpd_server:
            threading.Thread(target=httpd_server.shutdown).start()
        loop.call_soon_threadsafe(stop_event.set)

    signal.signal(signal.SIGINT, shutdown_handler)
    signal.signal(signal.SIGTERM, shutdown_handler)

    try:
        loop.run_until_complete(run_websocket_server(dashboard_server, stop_event, bind_host))
    except KeyboardInterrupt:
        pass
    finally:
        if httpd_server:
            httpd_server.server_close()
        if dashboard_server.security:
            dashboard_server.security.close()
        ros_node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
