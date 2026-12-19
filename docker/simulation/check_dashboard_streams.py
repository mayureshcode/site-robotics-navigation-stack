"""Loopback integration test with the installed browser overlay and a fake ROS node.

Optional development dependencies: websockets, playwright and Chromium.
No ROS, Docker, live credentials or robot commands are needed.
"""
import asyncio
import base64
from contextlib import asynccontextmanager
import hashlib
import http.server
import json
from pathlib import Path
import secrets
import shutil
import sys
import tempfile
import threading
import types
from unittest.mock import patch
from functools import partial

import websockets
from playwright.async_api import async_playwright

from patch_dashboard import patch_browser, patch_server, patch_viewer
from simulation_streams import packed_grid, CONTROL, PREVIEW

ROOT = Path(__file__).resolve().parents[2] / "src/niihan_dashboard"
sys.path.insert(0, str(ROOT))
from niihan_dashboard.industrial_api import ControlSession  # noqa: E402


def load_server():
    # Exercise the real server handler, auth, lease database and watchdog.
    import simulation_streams
    mocks = {"niihan_dashboard.simulation_streams": simulation_streams}
    for name, attr in [("rclpy", None), ("std_srvs.srv", "Trigger"),
                       ("ament_index_python.packages", "get_package_share_directory"),
                       ("niihan_dashboard.ros_bridge", "ROSBridgeNode")]:
        mocks[name] = types.ModuleType(name)
        if attr:
            setattr(mocks[name], attr, object)
    cfg = {"__name__": "test_dashboard"}
    with patch.dict(sys.modules, mocks):
        exec(patch_server((ROOT / "niihan_dashboard/dashboard_node.py").read_text()), cfg)
    return cfg["DashboardServer"]()


class FakeNode:
    _state_lock = threading.RLock()
    map_generation = pc_generation = image_generation = 1
    robot_model_generation = joint_state_generation = capture_generation = 0
    joint_state_json = robot_model_json = None
    pointcloud_data = [1., 2., 3.] * 10000
    pointcloud_metadata = {"stamp": 10.0}
    map_data = dict(type="map", width=600, height=600, resolution=.1,
                    frame_id="map", origin={"x": 0, "y": 0, "yaw": 0},
                    data=[-1, 0, 100] * 120000, grid_sha256="digest", map_id="site")
    stops = 0
    delay = False
    stall = False

    def get_camera_snapshot(self):
        return self.image_generation, json.dumps(dict(type="camera", image="A"*100000))

    def get_capture_snapshot(self):
        return 0, None

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=1))

    def get_parameter(self, _):
        return types.SimpleNamespace(value=True)

    def get_logger(self):
        return types.SimpleNamespace(error=print, info=print)

    def publish_api_permission(self, leased):
        self.leased = leased

    def process_command(self, command):
        assert command == {"action": "estop"}
        self.stops += 1
        return {"success": True}

    def get_telemetry_json(self):
        self.pc_generation += 1
        self.image_generation += 1
        self.map_generation += 1
        return json.dumps(dict(type="telemetry", mode="AUTO", estop=True,
                               hardware_health={"ready": True}, slam={"simulation": True},
                               map_id="site", pose=dict(x=0, y=0, z=0, yaw=0),
                               velocity=dict(linear_x=0, angular_z=0), localization={"source": "TF"},
                               mission={"waypoints": [], "state": "IDLE"}, geofence={"enabled": False}))


class QuietHTTP(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


@asynccontextmanager
async def web(directory, port):
    web_root = ROOT / "web"
    js = directory / "js"
    js.mkdir()
    shutil.copy(web_root / "index.html", directory)
    shutil.copy(web_root / "js/viewer2d.js", js)
    (js / "viewer3d.js").write_text(patch_viewer((web_root / "js/viewer3d.js").read_text()))
    dashboard = patch_browser((web_root / "js/dashboard.js").read_text())
    (js / "dashboard.js").write_text(dashboard.replace(":8081", f":{port}"))
    with http.server.ThreadingHTTPServer(("127.0.0.1", 0), partial(QuietHTTP, directory=str(directory))) as srv:
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            yield f"http://127.0.0.1:{srv.server_port}"
        finally:
            await asyncio.to_thread(srv.shutdown)


async def exercise(directory):
    key = secrets.token_urlsafe(48)
    auth = dict(action="authenticate", principal="operator", token=key)
    server = load_server()
    node = server.ros_node = FakeNode()
    server.security = ControlSession({"principals": {"operator": {
        "role": "operator", "token_sha256": hashlib.sha256(key.encode()).hexdigest()}}},
        directory / "test.sqlite")
    preview_clients = []
    renewals = []
    original = server.secured_command

    async def command(cmd, *args):
        if cmd["action"] == "renew_control":
            renewals.append(cmd["request_id"])
            if node.delay:
                await asyncio.sleep(1.5)
        return await original(cmd, *args)

    server.secured_command = command

    async def handle(socket):
        original_send = socket.send

        async def trace(message):
            packet = json.loads(message)
            if node.stall and packet.get("type") == "telemetry":
                return
            if packet.get("stream") == PREVIEW:
                preview_clients.append(socket)
            await original_send(message)
        socket.send = trace
        await server.ws_handler(socket)

    watchdog = asyncio.create_task(server.lease_watchdog())
    try:
        async with websockets.serve(handle, "127.0.0.1", 0, compression=None) as listener:
            port = listener.sockets[0].getsockname()[1]
            url = f"ws://127.0.0.1:{port}"
            async with websockets.connect(url) as client:
                await client.send(json.dumps(dict(auth, token="wrong", stream=PREVIEW)))
                await asyncio.wait_for(client.wait_closed(), 3)
                assert client.close_code == 1008 and not preview_clients
            async with websockets.connect(url) as client:
                await client.send(json.dumps(dict(auth, stream=PREVIEW)))
                assert json.loads(await client.recv())["stream"] == PREVIEW
                await client.send(json.dumps(dict(action="acquire_control", request_id="forbidden")))
                await asyncio.wait_for(client.wait_closed(), 3)
                assert client.close_code == 1008 and server.security.owner is None
            async with websockets.connect(url) as client:
                await client.send(json.dumps(dict(auth, stream=CONTROL)))
                assert json.loads(await client.recv())["stream"] == CONTROL
                packets = [json.loads(await client.recv()) for _ in range(6)]
                assert [p["type"] for p in packets].count("map") == 1
                assert all(p["type"] in ("map", "telemetry") for p in packets)
            async with web(directory, port) as address, async_playwright() as playwright:
                browser = await playwright.chromium.launch(executable_path=shutil.which("chromium"))
                page = await browser.new_page()
                page.set_default_timeout(6000)
                errors = []
                page.on("pageerror", lambda e: errors.append(str(e)))
                await page.goto(address)

                async def login():
                    await page.fill("#operator-token", key)
                    await page.click("#secure-connect")
                    await page.wait_for_function("authenticated && mapData?.map_id === 'site' && latestTelemetry")
                    assert await page.evaluate("Array.from(mapData.data.slice(0,3))") == [-1, 0, 100]
                    await page.click("#secure-acquire")
                    await page.wait_for_function("ownsControl")
                await login()
                await page.wait_for_function("document.getElementById('camera-stream').src.startsWith('data:')")
                await asyncio.sleep(2.6)
                assert len(renewals) >= 2 and len(set(renewals)) == len(renewals)
                await preview_clients[-1].close()
                await asyncio.sleep(1)
                assert await page.evaluate("ownsControl && authenticated") and node.stops == 0
                await page.click("#secure-release")
                await page.wait_for_function("!ownsControl && authenticated")
                assert node.stops == 1 and server.security.owner is None
                await page.click("#secure-acquire")
                await page.wait_for_function("ownsControl")
                node.delay = True
                await page.wait_for_function("!authenticated && !ownsControl")
                assert "acknowledgement" in await page.inner_text("#secure-state")
                await asyncio.sleep(1)
                assert node.stops == 2 and server.security.owner is None
                node.delay = False
                await page.uncheck("#sim-previews")
                await login()
                assert len(preview_clients) == 2
                await page.click("button:text-is('Disconnect')")
                await page.wait_for_function("!authenticated")
                assert node.stops == 3 and server.security.owner is None
                await login()
                node.stall = True
                await page.wait_for_function("!authenticated && !ownsControl")
                assert "Telemetry gap" in await page.inner_text("#secure-state")
                await asyncio.sleep(.3)
                assert node.stops == 4 and server.security.owner is None
                node.stall = False
                await login()
                server.stop_owner(server.security.owner)
                await page.wait_for_function("authenticated && !ownsControl && !pendingRenew")
                await asyncio.sleep(1)
                assert await page.evaluate("authenticated && !ownsControl && ws.readyState === 1")
                assert node.stops == 5 and server.security.owner is None
                await page.click("#secure-acquire")
                await page.wait_for_function("ownsControl")
                assert not errors, errors
                await browser.close()
    finally:
        watchdog.cancel()
        await asyncio.gather(watchdog, return_exceptions=True)
        server.security.close()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        asyncio.run(asyncio.wait_for(exercise(Path(tmp)), 40))
    print("Loopback dashboard tests passed")
