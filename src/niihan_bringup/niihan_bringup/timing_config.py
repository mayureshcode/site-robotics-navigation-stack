"""Startup-only timing profiles. No YAML may increase a safety ceiling."""
import json
import math
from pathlib import Path
import yaml


BOUNDS = dict(command=(.05, .25), health=(.10, .30), lease=(.10, .50),
              intent=(.10, .50), wheel=(.10, .50), policy=(.10, .50),
              map=(1., 3.), tf=(.10, .50))


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("Duplicate YAML keys in timing profile")
        return result


def read(root, name, fields, defaults=None):
    path = root / (name + ".yaml")
    data = yaml.load(path.read_text(), Loader=UniqueLoader)
    if defaults and type(data) is dict:
        data = {**defaults, **data}
        fields = [*fields, *defaults]
    if type(data) is not dict or set(data) != set(fields):
        raise ValueError(f"{path} requires exactly {sorted(fields)}")
    return data


def number(key, value, low, high):
    if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{key} must be finite in [{low}, {high}]")
    return float(value)


def load_profile(directory, sim):
    if not directory:
        from ament_index_python.packages import get_package_share_directory
        directory = Path(get_package_share_directory("niihan_bringup")) / "config"
    root = Path(directory)
    name = "simulation" if sim else "hardware_pi5"
    fields = ["profile", "use_sim_time", "sync_scan_tf"]
    defaults = None if sim else dict(operating_mode="hardware_preview", autonomy_validated=False)
    p = read(root, name, fields if sim else fields + ["limits", "drive_enabled"], defaults)
    if (type(sim) is not bool or p["use_sim_time"] is not sim or p["profile"] != name
            or type(p["sync_scan_tf"]) is not bool):
        raise ValueError("Timing profile and ROS clock must match")
    if not sim:
        if p["drive_enabled"] is not False or p["sync_scan_tf"] or type(p["limits"]) is not dict:
            raise ValueError("Hardware startup is observer-only. Keep drive_enabled and sync_scan_tf false")
        if p["operating_mode"] not in ("hardware_preview", "hardware_commissioning"):
            raise ValueError("Expected hardware_preview or hardware_commissioning")
        if type(p["autonomy_validated"]) is not bool or (
                p["autonomy_validated"] and p["operating_mode"] != "hardware_commissioning"):
            raise ValueError("autonomy_validated must be boolean and may only be true in commissioning")
        if set(p["limits"]) != set(BOUNDS):
            raise ValueError("Missing or unknown hardware limit")
        for key, (_, high) in BOUNDS.items():
            number(key, p["limits"][key], high, high)
        return p

    raw = read(root, "safety_limits", BOUNDS)
    p["limits"] = {}
    for key, (low, high) in BOUNDS.items():
        row = raw[key]
        if type(row) is not list or len(row) != 3:
            raise ValueError(f"{key} requires [min, value, max]")
        number(key + ".min", row[0], low, low)
        number(key + ".max", row[2], high, high)
        p["limits"][key] = number(key, row[1], low, high)

    nav = read(root, "navigation", ["controller_hz", "smoother_hz", "expected_planner_hz",
                                    "collision_transform_tolerance"])
    for key in ("controller_hz", "smoother_hz"):
        nav[key] = number(key, nav[key], 20., 40.)
    if nav["controller_hz"] != nav["smoother_hz"]:
        raise ValueError("Keep controller and smoother frequencies equal")
    key = "expected_planner_hz"
    nav[key] = number(key, nav[key], 1., 10.)
    key = "collision_transform_tolerance"
    nav[key] = number(key, nav[key], .01, .20)
    loc = read(root, "localization", ["override_glim", "downsample_resolution", "pose_max_age",
                                      "preprocess_threads", "odometry_threads"])
    if type(loc["override_glim"]) is not bool:
        raise ValueError("override_glim must be boolean")
    for key in ("preprocess_threads", "odometry_threads"):
        if type(loc[key]) is not int or not 1 <= loc[key] <= 4:
            raise ValueError(f"{key} must be an integer in [1, 4]")
    loc["downsample_resolution"] = number("voxel", loc["downsample_resolution"], .10, .30)
    loc["pose_max_age"] = number("pose_max_age", loc["pose_max_age"], .1, 1.)
    return dict(p, navigation=nav, localization=loc)


def simulation_overlay(profile, params, tmp_glim):
    if profile["profile"] != "simulation" or not profile["use_sim_time"]:
        raise ValueError("Simulation only")
    nav = profile["navigation"]
    for node, param, key in [
        ("controller_server", "controller_frequency", "controller_hz"),
        ("velocity_smoother", "smoothing_frequency", "smoother_hz"),
        ("planner_server", "expected_planner_frequency", "expected_planner_hz"),
        ("collision_monitor", "transform_tolerance", "collision_transform_tolerance")]:
        params[node]["ros__parameters"][param] = nav[key]
    loc = profile["localization"]
    if loc["override_glim"]:
        index = json.loads((tmp_glim / "config.json").read_text())["global"]
        for key, filename, section, values in [
            ("config_preprocess", "config_preprocess.json", "preprocess",
             dict(downsample_resolution=loc["downsample_resolution"], num_threads=loc["preprocess_threads"])),
            ("config_odometry", "config_odometry_cpu.json", "odometry_estimation",
             dict(num_threads=loc["odometry_threads"]))]:
            if index[key] != filename:
                raise ValueError(f"Unsupported GLIM file for simulation tuning: {index[key]}")
            path = tmp_glim / filename
            data = json.loads(path.read_text())
            data[section].update(values)
            path.write_text(json.dumps(data, indent=2))
