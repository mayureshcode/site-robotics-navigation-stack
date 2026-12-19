"""Optional timing diagnostics. Never take a motion decision here."""
from functools import wraps
import json
import math
import time


def timed(method):
    @wraps(method)
    def measured(self, *args, **kwargs):
        if not getattr(self, 'timing_diagnostics', False):
            return method(self, *args, **kwargs)
        start = time.monotonic()
        try:
            return method(self, *args, **kwargs)
        finally:
            elapsed = time.monotonic() - start
            if elapsed > .020:
                self.get_logger().warning(f"slow_callback {method.__name__} duration_s={elapsed:.6f}")
    return measured


def summary(values):
    data = sorted(values)
    if not data:
        return {"n": 0}
    return dict(n=len(data), min=data[0], mean=sum(data)/len(data),
                p95=data[math.ceil(.95*len(data))-1], max=data[-1])


class CommandIntervals:
    def __init__(self):
        self.last = None
        self.next_report = time.monotonic() + 10
        self.values = []

    def add(self, now, logger):
        if self.last is not None:
            interval = now - self.last
            self.values.append(interval)
            if interval > .100:
                logger.warning(f"gateway_input gap_s={interval:.6f}")
        self.last = now
        if now >= self.next_report or len(self.values) >= 1000:
            logger.info("gateway_input_s " + json.dumps(summary(self.values)))
            self.values.clear()
            self.next_report = now + 10


def fault(name, age=None, limit=None, clock="steady"):
    return dict(prerequisite=name, age_s=age if age is not None and math.isfinite(age) else None,
                limit_s=limit, clock=clock)
