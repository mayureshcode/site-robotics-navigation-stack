#!/usr/bin/env python3
"""Read-only API smoke probe; never acquires control or sends motion."""
import argparse
import asyncio
import json
from pathlib import Path
import uuid
import websockets

async def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--token-file",required=True,type=Path)
    parser.add_argument("--principal",default="observer")
    parser.add_argument("--url",default="ws://127.0.0.1:8081")
    args=parser.parse_args()
    token=args.token_file.read_text().strip()
    async with websockets.connect(args.url,max_size=16*1024*1024) as ws:
        await ws.send(json.dumps({"action":"authenticate","principal":args.principal,"token":token}))
        auth=json.loads(await asyncio.wait_for(ws.recv(),5))
        assert auth.get("type")=="authentication" and auth.get("success") is True
        print("PASS authentication")
        request=uuid.uuid4().hex
        await ws.send(json.dumps({"action":"get_robot_info","request_id":request}))
        telemetry=False; info=False
        deadline=asyncio.get_running_loop().time()+10
        while not(telemetry and info):
            remaining=deadline-asyncio.get_running_loop().time()
            if remaining<=0: raise TimeoutError("Required messages unavailable")
            message=json.loads(await asyncio.wait_for(ws.recv(),remaining))
            assert all(k in message for k in ("emitted_utc","ros_time","clock_type"))
            if message.get("type")=="telemetry":
                assert all(k in message for k in ("pose_valid","battery","map_id","map_policy_ready","hardware_health"))
                telemetry=True
            elif message.get("type")=="robot_info" and message.get("request_id")==request:
                assert "cameras" in message and "robot_serial" in message and "board_id" in message
                info=True
        print("PASS telemetry schema and robot information; no movement requested")

if __name__=="__main__":
    asyncio.run(main())
