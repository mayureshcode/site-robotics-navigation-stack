import base64
import hashlib
import json
import pytest
from niihan_dashboard.industrial_api import ControlSession, MissionStore, CaptureStore, battery_payload, envelope, capture_spec, hold_decision

def test_map_bound_plan_roundtrip(tmp_path):
    store = MissionStore(tmp_path)
    store.save("route-1", "map-a", [{"x": 1, "y": 2, "z": 0}], {"polygon": []})
    assert store.load("route-1", "map-a")["waypoints"][0]["x"] == 1
    with pytest.raises(ValueError):
        store.load("route-1", "map-b")
    with pytest.raises(ValueError):
        store.save("../escape", "map-a", [], {})
    with pytest.raises(ValueError):
        store.save("missing", None, [], {})

def test_battery_never_fabricates_unknown():
    assert battery_payload(float("nan"), 0, True)["percentage"] is None
    assert battery_payload(.75, 1, False)["percentage"] is None
    assert battery_payload(.75, 1, True) == {"available": True, "percentage": 75.0, "charging_state": "charging"}
    assert envelope({"type": "map"}, 1.2, True)["clock_type"] == "simulation"

def test_exclusive_lease_and_durable_replay_rejection(tmp_path):
    token = "x" * 48
    cfg = {"principals": {"alice": {"role": "operator", "token_sha256": hashlib.sha256(token.encode()).hexdigest()}}}
    now = [0.]
    path = tmp_path / "audit.sqlite"
    session = ControlSession(cfg, path, lambda: now[0])
    assert session.authenticate("alice", token) == "operator"
    assert session.authenticate("alice", "wrong") is None
    assert session.acquire("one")
    assert not session.acquire("two")
    now[0] = 4.
    assert session.expired()
    assert not session.acquire("two")
    assert session.release("one")
    assert session.acquire("two")
    assert session.begin("alice", "request-1", "start_mission")
    session.finish("alice", "request-1", {"success": True})
    assert not session.begin("alice", "request-1", "start_mission")
    session.close()
    session = ControlSession(cfg, path)
    assert not session.begin("alice", "request-1", "start_mission")
    session.close()


def test_capture_store_and_supported_view(tmp_path):
    store = CaptureStore(tmp_path)
    image = base64.b64encode(b"\xff\xd8example\xff\xd9").decode()
    record = store.save(image, {"map_id": "map-a", "waypoint_id": 2, "stamp": 4.2})
    assert store.read(record["capture_id"])["image"] == image
    assert capture_spec({"camera_name": "front", "side": "front"})["side"] == "front"
    with pytest.raises(ValueError):
        capture_spec({"camera_name": "rear", "side": "rear"})
    with pytest.raises(ValueError):
        store.read("../outside")


def test_hold_never_resumes_without_cancel_and_clear():
    assert hold_decision(5,0,2,False,True,60,1)=="wait"
    assert hold_decision(5,0,None,True,True,60,1)=="wait"
    assert hold_decision(5,0,4.8,True,True,60,1)=="wait"
    assert hold_decision(5,0,2,True,False,60,1)=="wait"
    assert hold_decision(5,0,2,True,True,60,1)=="resume"
    assert hold_decision(60,0,2,True,True,60,1)=="abort"
