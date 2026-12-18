"""Local simulation dashboard streams. Authentication and leases live in DashboardServer."""
import asyncio
from array import array
from base64 import b64encode
import json

CONTROL = "sim-control-v1"
PREVIEW = "sim-preview-v1"


def packed_grid(grid):
    # ROS cells are signed, including -1 for unknown. Preserve every cell.
    out = dict(grid)
    cells = array("b", out.pop("data"))
    if len(cells) != grid["width"] * grid["height"]:
        raise ValueError("Invalid grid dimensions")
    out["cells_i8"] = b64encode(cells).decode("ascii")
    return out


async def control_stream(node, send):
    generation = -1
    key = None
    while True:
        await send(json.loads(node.get_telemetry_json()))
        if node.map_generation != generation:
            # ROSBridge replaces the whole grid at each revision. Snapshot the
            # reference atomically, then encode outside the ROS callback lock.
            with node._state_lock:
                generation, grid = node.map_generation, node.map_data
            if grid:
                fingerprint = grid.get("grid_sha256")
                current = (grid.get("map_id"), fingerprint or generation,
                           grid["width"], grid["height"], grid.get("resolution"),
                           grid.get("origin"), grid.get("frame_id"))
                if current != key:
                    packet = await asyncio.to_thread(packed_grid, grid)
                    if node.map_data is grid:
                        await send(packet)
                        key = current
        await asyncio.sleep(.1)


def cloud_snapshot(node):
    # Only sample display points. Never modify SLAM or collision data.
    with node._state_lock:
        generation = node.pc_generation
        points = node.pointcloud_data
        metadata = node.pointcloud_metadata or {}
    if not points:
        return generation, None
    step = 3 * max(1, (len(points) + 8999) // 9000)
    sample = [v for i in range(0, len(points), step) for v in points[i:i+3]]
    return generation, dict(metadata, type="pointcloud", data=sample)


async def preview_stream(node, send):
    # Independent TCP backpressure. Never enqueue a history of visual frames.
    seen = {}
    while True:
        for name in ("robot_model", "joint_state"):
            generation = getattr(node, name + "_generation")
            if generation != seen.get(name):
                raw = getattr(node, name + "_json")
                if raw:
                    await send(json.loads(raw))
                    seen[name] = generation
        if node.pc_generation != seen.get("cloud"):
            seen["cloud"], frame = cloud_snapshot(node)
            if frame:
                await send(frame)
        for name, getter in (("image", node.get_camera_snapshot),
                             ("capture", node.get_capture_snapshot)):
            if getattr(node, name + "_generation") != seen.get(name):
                seen[name], raw = getter()
                if raw:
                    await send(json.loads(raw))
        await asyncio.sleep(.5)


async def serve_stream(server, socket, stream, connection, receive, envelope):
    """Run only after the normal credential check. Preview has no command path."""
    node = server.ros_node
    logger = node.get_logger()
    label = "preview" if stream == PREVIEW else "control"

    async def send(payload):
        packet = envelope(payload, node.get_clock().now().nanoseconds / 1e9,
                          bool(node.get_parameter("use_sim_time").value))
        # One complete (unfragmented) WebSocket message per send.
        await socket.send(json.dumps(packet, separators=(",", ":"), allow_nan=False))
        await asyncio.sleep(0)

    async def reject_commands():
        async for _ in socket:
            await socket.close(code=1008, reason="Read-only preview")
            return

    sender = preview_stream if stream == PREVIEW else control_stream
    tasks = [asyncio.create_task(sender(node, send)),
             asyncio.create_task(reject_commands() if stream == PREVIEW else receive())]
    failure = None
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            if not task.cancelled() and task.exception():
                failure = type(task.exception()).__name__
    finally:
        # Never wait for network drains before stopping a departing owner.
        if stream == CONTROL:
            server.stop_owner(connection)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        if failure and not failure.startswith("ConnectionClosed"):
            logger.error(f"Simulation {label} task failed: {failure}")
            await socket.close(code=1011, reason="Dashboard stream failed")
        code = getattr(socket, "close_code", None)
        reason = getattr(socket, "close_reason", "") or ""
        # Never log arbitrary text sent by a client.
        category = next((name for name in ("Telemetry gap", "Control acknowledgement",
                         "Control renewal", "Signed out", "Invalid visual map")
                         if reason.startswith(name)), "other")
        logger.info(f"Simulation dashboard {label} ended: code={code} reason={category} error={failure}")
