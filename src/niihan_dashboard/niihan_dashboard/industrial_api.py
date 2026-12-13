"""Robot-side API primitives. ROS-independent, fail-closed, no automatic replay."""
import base64
import hashlib
import hmac
import json
import math
import os
import re
import sqlite3
import shutil
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

IDENT = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}\Z")
REQUEST = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}\Z")

def utc_now():
    return datetime.now(timezone.utc).isoformat()

def envelope(payload, ros_time, simulated):
    out = dict(payload)
    out["emitted_utc"] = utc_now()
    out["ros_time"] = ros_time
    out["clock_type"] = "simulation" if simulated else "ros_system"
    return out

def battery_payload(percentage, status, fresh):
    valid = fresh and math.isfinite(percentage) and 0 <= percentage <= 1
    labels = {1: "charging", 2: "discharging", 3: "not_charging", 4: "full"}
    return {"available": bool(valid), "percentage": percentage * 100 if valid else None,
            "charging_state": labels.get(status, "unknown") if fresh else "unknown"}

class MissionStore:
    """Persist editable plans, never active execution. Map identity is mandatory."""
    def __init__(self, directory):
        self.directory = Path(directory).expanduser()

    def _path(self, name):
        if not isinstance(name, str) or not IDENT.fullmatch(name):
            raise ValueError("Invalid mission name")
        return self.directory / (name + ".json")

    def save(self, name, map_id, waypoints, geofence):
        if not isinstance(map_id, str) or not map_id:
            raise ValueError("A fresh map identity is required")
        path = self._path(name)
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        temporary = path.with_name("." + uuid.uuid4().hex + ".tmp")
        record = {"schema": 1, "map_id": map_id, "waypoints": waypoints,
                  "geofence": geofence, "saved_utc": utc_now()}
        try:
            with os.fdopen(os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as stream:
                json.dump(record, stream, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)
        return record

    def load(self, name, map_id):
        if not map_id:
            raise ValueError("A fresh map identity is required")
        record = json.loads(self._path(name).read_text())
        if record.get("schema") != 1 or record.get("map_id") != map_id:
            raise ValueError("Saved mission is incompatible with the active map")
        return record

class ControlSession:
    """Named principals, exclusive expiring lease and durable command IDs.

    Tokens are random operator/viewer secrets; configuration contains SHA256
    digests only. Transport must remain loopback or be protected by TLS proxy.
    The caller must assert software stop on a lost lease or audit failure.
    """
    def __init__(self, config, database, clock=time.monotonic):
        principals = config.get("principals")
        if not isinstance(principals, dict) or not principals:
            raise ValueError("At least one named principal is required")
        self.principals = {}
        for name, spec in principals.items():
            if not IDENT.fullmatch(name) or spec.get("role") not in ("viewer", "operator"):
                raise ValueError("Invalid principal")
            digest = spec.get("token_sha256", "")
            if not re.fullmatch(r"[0-9a-f]{64}", digest):
                raise ValueError("Invalid token digest")
            self.principals[name] = (spec["role"], digest)
        if not any(role == "operator" for role, _ in self.principals.values()):
            raise ValueError("An operator principal is required")
        self.clock = clock
        self.ttl = float(config.get("lease_seconds", 3.0))
        if not 1 <= self.ttl <= 10:
            raise ValueError("Lease TTL must be between 1 and 10 seconds")
        self.owner = None
        self.deadline = 0.0
        database = Path(database).expanduser()
        database.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.db = sqlite3.connect(database, timeout=1)
        os.chmod(database, 0o600)
        self.db.execute("PRAGMA journal_mode=WAL")
        self.db.execute("PRAGMA synchronous=FULL")
        self.db.execute("CREATE TABLE IF NOT EXISTS commands (principal TEXT, request_id TEXT, action TEXT, received_utc TEXT, result TEXT, PRIMARY KEY(principal, request_id))")
        self.db.commit()

    def authenticate(self, name, token):
        if not isinstance(name, str) or not isinstance(token, str) or not 32 <= len(token) <= 512:
            return None
        spec = self.principals.get(name)
        if spec is None:
            return None
        return spec[0] if hmac.compare_digest(spec[1], hashlib.sha256(token.encode()).hexdigest()) else None

    def expired(self):
        return self.owner is not None and self.clock() >= self.deadline

    def acquire(self, connection):
        # Expired owner must be explicitly stopped before granting a new lease.
        if self.owner is not None and (self.owner != connection or self.expired()):
            return False
        self.owner = connection
        self.deadline = self.clock() + self.ttl
        return True

    def owns(self, connection):
        return self.owner == connection and not self.expired()

    def release(self, connection):
        if self.owner != connection:
            return False
        self.owner = None
        self.deadline = 0.0
        return True

    def begin(self, principal, request_id, action):
        if not isinstance(request_id, str) or not REQUEST.fullmatch(request_id):
            raise ValueError("A valid request_id is required")
        try:
            with self.db:
                self.db.execute("INSERT INTO commands VALUES (?, ?, ?, ?, NULL)",
                                (principal, request_id, action, utc_now()))
        except sqlite3.IntegrityError:
            return False
        return True

    def finish(self, principal, request_id, response):
        with self.db:
            self.db.execute("UPDATE commands SET result=? WHERE principal=? AND request_id=?",
                            (json.dumps(response, allow_nan=False), principal, request_id))

    def close(self):
        self.db.close()


def capture_spec(value):
    if not isinstance(value, dict) or value.get("camera_name") != "front" or value.get("side") != "front":
        raise ValueError("Only the commissioned front camera/front view is supported")
    return {"camera_name": "front", "side": "front"}

class CaptureStore:
    """A capture is published only after JPEG and metadata have been written."""
    def __init__(self, directory):
        self.directory = Path(directory).expanduser()

    def save(self, image, metadata):
        data = base64.b64decode(image, validate=True)
        if not 4 <= len(data) <= 5*1024*1024 or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
            raise ValueError("Invalid JPEG capture")
        capture_id = uuid.uuid4().hex
        record = dict(metadata, capture_id=capture_id, type="capture_done", stored_utc=utc_now())
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        if shutil.disk_usage(self.directory).free < 1073741824:
            raise OSError('Insufficient free space for required evidence')
        pending = self.directory / ("." + capture_id)
        pending.mkdir(mode=0o700)
        try:
            for name, payload in (("image.jpg", data),
                                  ("metadata.json", json.dumps(record, allow_nan=False).encode())):
                with os.fdopen(os.open(pending / name, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as stream:
                    stream.write(payload)
                    stream.flush()
                    os.fsync(stream.fileno())
            os.replace(pending, self.directory / capture_id)
        finally:
            if pending.exists():
                for child in pending.iterdir():
                    child.unlink()
                pending.rmdir()
        return record

    def read(self, capture_id):
        if not isinstance(capture_id, str) or not re.fullmatch(r"[0-9a-f]{32}", capture_id):
            raise ValueError("Invalid capture ID")
        folder = self.directory / capture_id
        record = json.loads((folder / "metadata.json").read_text())
        return {**record, "type": "capture", "image": base64.b64encode((folder / "image.jpg").read_bytes()).decode()}


def hold_decision(now, started, clear_since, cancellation_complete, ready, timeout, dwell):
    """Do not resume until the action is terminal and explicit clearance persists."""
    if now-started >= timeout:
        return "abort"
    if cancellation_complete and ready and clear_since is not None and now-clear_since >= dwell:
        return "resume"
    return "wait"
