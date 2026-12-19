"""Offline analysis of a timing_scenario.py directory. No ROS required."""
from collections import defaultdict
import json
import math
from pathlib import Path
import sys


def stats(data):
    data = sorted(data)
    if not data:
        return {"n": 0}
    return {"n": len(data), "min": data[0], "mean": sum(data)/len(data),
            "p95": data[math.ceil(.95*len(data))-1], "max": data[-1]}


def analyze(directory):
    samples = defaultdict(list)
    previous = {}
    guards, missions, errors = [], [], []
    start = end = None
    active_at = None
    active_seconds = 0.
    for line in (directory / "trace.jsonl").read_text().splitlines():
        if not line.startswith("{"):
            continue
        row = json.loads(line)
        event, t = row["event"], row["t"]
        if event == "start":
            start = t
        elif event == "end":
            end = t
        elif event == "intent":
            if row["active"]:
                active_at = t
            elif active_at is not None:
                active_seconds += t-active_at
                active_at = None
        elif event == "mission":
            missions.append([row["state"], row["reached"]])
        elif event == "guard":
            if row["latched"]:
                guards.append(row)
        elif event == "sample":
            name = row["name"]
            old = previous.get(name)
            if old:
                interval = t-old["t"]
                samples[name+".receive"].append(interval)
                active = row["epoch"] is not None and row["epoch"] == old["epoch"]
                if active:
                    samples[name+".active_receive"].append(interval)
                if row["source"] and old["source"]:
                    delta = (row["source"]-old["source"])*1e-9
                    if delta > 0:
                        samples[name+".dds"].append(delta)
                        if active:
                            samples[name+".active_dds"].append(delta)
                    else:
                        errors.append(name)
            if row["age"] is not None:
                samples[name+".age"].append(row["age"])
            previous[name] = row
    if active_at is not None and end:
        active_seconds += end-active_at
    lines = (directory/"container.log").read_text(errors="replace").splitlines()
    counts = {
        "protected_command_timeout": sum("protected_command_timeout cause=" in line for line in lines),
        "protected_latches_seen": sum(g["reason"] == "protected_command_timeout" for g in guards),
        "collision_tf_extrapolation": sum("collision_monitor" in line and "extrapolation" in line for line in lines),
        "localization_stops": sum("Localization unavailable or stale" in line for line in lines),
        "interlock_latches": sum(g["reason"] == "interlock_unavailable" for g in guards),
        "slow_callbacks": sum("slow_callback " in line for line in lines),
    }
    elapsed = end-start if start is not None and end is not None else 0
    intervals = samples["safe.active_receive"]
    missing = [name for name in ("controller.active_receive", "smoother.active_receive",
        "selected.active_receive", "safe.active_receive", "glim.age", "map>odom.age",
        "odom>base_nav.age", "scan.age", "wheel.age") if not samples[name]]
    return dict(recording_complete=(directory/"complete").is_file() and elapsed >= 600,
        duration_s=elapsed, observed_intent_s=active_seconds, mission=missions,
        route_completed=missions == [["READY", 0], ["RUNNING", 0], ["COMPLETED", 5]],
        missing=missing, events=counts, latches=guards, nonincreasing_dds=len(errors),
        margin_to_250ms_s=.25-max(intervals) if intervals else None,
        seconds={key:stats(data) for key,data in sorted(samples.items())},
        receive_hz={k[:-8]:len(v)/sum(v) for k,v in samples.items()
                    if k.endswith(".receive") and v and sum(v)>0})


if __name__ == "__main__":
    print(json.dumps(analyze(Path(sys.argv[1])), indent=2))
