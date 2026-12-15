#!/usr/bin/env python3
"""Import reviewed local simulation sources; do not copy entire workspaces or secrets."""
import argparse
import hashlib
import json
import os
import re
import shutil
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "simulation" / "vendor"
HOME = Path.home()
MAX_BYTES = 95 * 1024**2
EXCLUDED = {".git", ".deps", ".binary", ".runtime", "build", "install", "log",
            "__pycache__", ".pytest_cache", "credentials", ".env", "security.json"}
EXCLUDED_SUFFIX = {".token", ".mcap", ".db3", ".sqlite", ".sqlite3", ".bag", ".pyc", ".pem", ".key", ".blend", ".npz"}
SOURCE_TOP = {"package.xml", "setup.py", "setup.cfg", "CMakeLists.txt", "README.md",
              "LICENSE", "LICENSE.txt", "NOTICE", "resource", "launch", "config",
              "rviz", "urdf", "models", "worlds", "scripts", "test", "tests",
              "niihan_description", "warehouse_description", "meshes"}

def require(path):
    if not path.is_file():
        raise SystemExit("Missing required source: " + str(path))
    return path

def copy_file(src, dst):
    if src.is_symlink():
        raise SystemExit("Resolve symlink before importing: " + str(src))
    if src.stat().st_size > MAX_BYTES:
        raise SystemExit("File exceeds 95 MiB Git threshold; use an approved asset/LFS workflow: " + str(src))
    if src.suffix.lower() in {".sdf", ".urdf", ".xacro", ".xml", ".config", ".yaml"}:
        content = src.read_text(errors="replace")
        if re.search(r'(?:file://)?/(?:home|Users|mnt)/[^\s"<>]+', content):
            raise SystemExit("Replace machine-specific absolute asset paths before importing: " + str(src))
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)

def copy_package(src, dst, required):
    for name in required:
        require(src / name)
    for current, dirs, files in os.walk(src, followlinks=False):
        here = Path(current)
        rel = here.relative_to(src)
        dirs[:] = [d for d in dirs if d not in EXCLUDED and not d.startswith(".")]
        if not rel.parts:
            dirs[:] = [d for d in dirs if d in SOURCE_TOP]
            files = [f for f in files if f in SOURCE_TOP]
        for d in dirs:
            if (here / d).is_symlink():
                raise SystemExit("Resolve directory symlink before importing: " + str(here / d))
        for f in files:
            p = here / f
            if f.startswith(".") or f in EXCLUDED or ".sqlite" in f or p.suffix.lower() in EXCLUDED_SUFFIX:
                continue
            copy_file(p, dst / rel / f)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seaport", type=Path, default=HOME / "surveillance_project/niihan_ws/src/niihan_description")
    p.add_argument("--warehouse", type=Path, default=HOME / "robotics_portfolio/warehouse-surveillance-ugv/src/warehouse_description")
    p.add_argument("--adapters", type=Path, default=HOME / "robotics_delivery/simulation_validation")
    p.add_argument("--recorder", type=Path, default=HOME / "Downloads/hospital_dataset_standalone")
    a = p.parse_args()
    if DEST.exists():
        raise SystemExit("simulation/vendor already exists; review and remove or move it before importing a fresh bundle")
    DEST.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="site-sim-import-", dir=DEST.parent) as tmp:
        stage = Path(tmp) / "vendor"
        copy_package(a.seaport, stage / "seaport" / "niihan_description",
                     ["package.xml", "setup.py", "launch/niihan_gazebo.launch.py",
                      "worlds/site_robotics_seaport.sdf", "urdf/niihan.urdf.xacro"])
        copy_package(a.warehouse, stage / "warehouse" / "warehouse_description",
                     ["package.xml", "setup.py", "launch/warehouse_gazebo.launch.py",
                      "worlds/warehouse_surveillance.sdf", "worlds/hospital_site.sdf",
                      "urdf/warehouse.urdf.xacro", "urdf/hospital_compact_rover.urdf.xacro",
                      "models/hospital_site/meshes/hospital_5room_final.glb"])
        for src, name in [("seaport_sim_drive_adapter.py", "seaport.py"),
                          ("hospital_sim_drive_adapter.py", "warehouse.py")]:
            copy_file(require(a.adapters / src), stage / "adapters" / name)
        for name in ("generate_hospital_dataset.sh", "scenario_controller.py", "extract_video.py",
                     "mcap.yaml", "qos.yaml", "README.md"):
            copy_file(require(a.recorder / name), stage / "recorder" / name)
        manifest = {f.relative_to(stage).as_posix(): hashlib.sha256(f.read_bytes()).hexdigest()
                    for f in sorted(stage.rglob("*")) if f.is_file()}
        (stage / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        stage.rename(DEST)
    print("Imported", len(manifest), "files into", DEST)
    print("Review assets, licenses, diffs and manifest before committing; no git push performed.")

if __name__ == "__main__":
    main()
