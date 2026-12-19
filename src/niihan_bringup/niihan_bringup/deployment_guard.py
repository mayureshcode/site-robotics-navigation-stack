"""Deterministic application-level motion interlocks; not safety-rated.

Time arguments are monotonic seconds. The caller supplies independently
validated health/authority inputs. Reset never authorizes a cached command.
"""
import math
from dataclasses import dataclass

@dataclass
class FaultLatch:
    latched: bool = True
    reason: str = "startup"
    epoch: float = math.inf

    first_fault: dict | None = None

    def trip(self, reason, detail=None):
        if not self.latched:
            self.reason = str(reason)
            self.first_fault = dict(detail) if detail else None
        self.latched = True
        self.epoch = math.inf

    def reset(self, now, prerequisites_ok, stationary, idle):
        if not all((math.isfinite(now), prerequisites_ok, stationary, idle)):
            return False
        self.first_fault = None
        self.latched = False
        self.reason = ""
        self.epoch = now
        return True

    def permits(self, now, received, prerequisites_ok, intent):
        if not prerequisites_ok:
            self.trip("interlock_unavailable")
        return (not self.latched and bool(intent) and
                math.isfinite(received) and self.epoch < received <= now)

def fresh(now, received, timeout):
    return all(math.isfinite(x) for x in (now, received, timeout)) and 0 <= now-received <= timeout

def sample_valid(stamp, previous, ros_now, timeout):
    return stamp > 0 and stamp > previous and -.05 <= ros_now-stamp <= timeout

def cap_increase(previous, requested, acceleration, dt):
    """Limit acceleration magnitude; safety reductions/zero are never delayed."""
    if not all(math.isfinite(x) for x in (previous, requested, acceleration, dt)) or acceleration <= 0 or dt < 0:
        return 0.
    if previous*requested < 0:
        return 0.  # break before reversing
    if abs(requested) <= abs(previous):
        return requested
    return math.copysign(min(abs(requested), abs(previous)+acceleration*min(dt,.05)),requested)

def approach_margin(footprint_radius, uncertainty, speed, reaction, deceleration):
    """Illustrative engineering envelope; inputs must be physically commissioned."""
    values=(footprint_radius,uncertainty,speed,reaction,deceleration)
    if not all(math.isfinite(v) for v in values) or min(values[:4])<0 or deceleration<=0:
        raise ValueError("Invalid braking envelope")
    return footprint_radius+uncertainty+speed*reaction+speed*speed/(2*deceleration)

def pose_continuous(previous, current, dt, max_translation, max_rotation):
    if not all(math.isfinite(x) for x in (*previous,*current,dt,max_translation,max_rotation)) or dt<=0:
        return False
    angle=math.atan2(math.sin(current[2]-previous[2]),math.cos(current[2]-previous[2]))
    return math.hypot(current[0]-previous[0],current[1]-previous[1])<=max_translation and abs(angle)<=max_rotation


def grid_fingerprint(frame,width,height,resolution,origin,data):
    """Hash the exact planar occupancy content and geometry, excluding timestamps."""
    import hashlib
    import struct
    import numpy as np
    if (not isinstance(frame,str) or not frame or width<=0 or height<=0
            or width*height>4000000 or not math.isfinite(resolution) or resolution<=0
            or len(origin)!=3 or not all(math.isfinite(v) for v in origin)):
        raise ValueError("Invalid occupancy geometry")
    cells=np.asarray(data)
    if cells.size!=width*height or not np.isin(cells,[-1,*range(101)]).all():
        raise ValueError("Invalid occupancy cells")
    h=hashlib.sha256(frame.encode()+b"\0")
    h.update(struct.pack("<IIfddd",width,height,resolution,*origin))
    h.update(cells.astype(np.int8).tobytes())
    return h.hexdigest()
