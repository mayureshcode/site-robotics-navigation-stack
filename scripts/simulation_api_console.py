#!/usr/bin/env python3
"""Local simulation-only API console; never sends an automatic goal or reset."""
import argparse
import asyncio
import json
import sys
import uuid
from pathlib import Path

import websockets

def compact(message):
    keys=("map_id","pose","pose_valid","nav2_ready","estop","mode","map_policy_ready",
          "motion_guard","hardware_health","navigation","localization")
    return {key:message.get(key) for key in keys}

async def run(args):
    token=args.token_file.read_text().strip()
    latest={}
    requests={}
    done=asyncio.Event()
    async with websockets.connect("ws://127.0.0.1:8081",max_size=32*1024*1024) as ws:
        await ws.send(json.dumps({"action":"authenticate","principal":args.principal,"token":token}))
        auth=json.loads(await asyncio.wait_for(ws.recv(),5))
        if auth.get("type")!="authentication" or not auth.get("success") or auth.get("role")!="operator":
            raise RuntimeError("Operator authentication failed")
        if auth.get("clock_type")!="simulation":
            raise RuntimeError("Physical-clock endpoint refused")
        async def send(cmd):
            cmd=dict(cmd,request_id=uuid.uuid4().hex)
            future=asyncio.get_running_loop().create_future()
            requests[cmd["request_id"]]=future
            try:
                await ws.send(json.dumps(cmd,allow_nan=False))
                return await asyncio.wait_for(future,5)
            finally:
                requests.pop(cmd["request_id"],None)
        async def read():
            try:
                async for raw in ws:
                    msg=json.loads(raw)
                    if msg.get("clock_type")!="simulation":
                        raise RuntimeError("Non-simulation message; stopping")
                    if msg.get("type")=="telemetry":
                        latest.clear()
                        latest.update(msg)
                    f=requests.get(msg.get("request_id"))
                    if f and not f.done():
                        f.set_result(msg)
            finally:
                done.set()
        reader=asyncio.create_task(read())
        renewal=None
        try:
            for _ in range(50):
                if latest or done.is_set():break
                await asyncio.sleep(.1)
            if latest.get("slam",{}).get("simulation") is not True:
                raise RuntimeError("Verified simulation SLAM status unavailable")
            result=await send({"action":"acquire_control"})
            if not result.get("success"):
                raise RuntimeError("Control lease refused")
            async def renew():
                try:
                    while not done.is_set():
                        await asyncio.sleep(1.)
                        reply=await send({"action":"renew_control"})
                        if not reply.get("success"):
                            raise RuntimeError("Lease lost")
                finally:
                    done.set()
            renewal=asyncio.create_task(renew())
            print("Lease acquired. No goal or reset has been sent.")
            print("Commands: status | quit | JSON object with action; map_id attached when available.")
            loop=asyncio.get_running_loop()
            queue=asyncio.Queue()
            def stdin_ready():
                line=sys.stdin.readline()
                queue.put_nowait(line)
            loop.add_reader(sys.stdin.fileno(),stdin_ready)
            try:
                while not done.is_set():
                    print("simulation> ",end="",flush=True)
                    line_task=asyncio.create_task(queue.get())
                    stop_task=asyncio.create_task(done.wait())
                    completed,pending=await asyncio.wait([line_task,stop_task],return_when=asyncio.FIRST_COMPLETED)
                    for task in pending: task.cancel()
                    await asyncio.gather(*pending,return_exceptions=True)
                    if stop_task in completed:break
                    line=line_task.result()
                    if not line or line.strip()=="quit":break
                    if line.strip()=="status":
                        print(json.dumps(compact(latest),indent=2))
                        continue
                    try:
                        cmd=json.loads(line)
                        if not isinstance(cmd,dict) or not isinstance(cmd.get("action"),str):
                            raise ValueError("Expected a JSON object with action")
                        if cmd["action"] in ("authenticate","acquire_control","renew_control","release_control"):
                            raise ValueError("Session commands are managed by the console")
                        if latest.get("slam",{}).get("simulation") is not True:
                            raise RuntimeError("Simulation status lost")
                        cmd.setdefault("map_id",latest.get("map_id"))
                        result=await send(cmd)
                        # Never dump bulk evidence, map data or image bytes to the terminal.
                        print(json.dumps({k:v for k,v in result.items() if k not in ("image","data")},indent=2))
                    except (ValueError,TypeError) as exc:
                        print(f"Invalid command: {exc}")
            finally:
                loop.remove_reader(sys.stdin.fileno())
        finally:
            if renewal:
                renewal.cancel()
                await asyncio.gather(renewal,return_exceptions=True)
            if not reader.done():
                try:
                    await send({"action":"estop"})
                    await send({"action":"release_control"})
                except Exception:
                    pass  # Disconnect/lease watchdog is the independent fallback.
            reader.cancel()
            await asyncio.gather(reader,return_exceptions=True)

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--token-file",type=Path,required=True)
    parser.add_argument("--principal",default="operator")
    asyncio.run(run(parser.parse_args()))
