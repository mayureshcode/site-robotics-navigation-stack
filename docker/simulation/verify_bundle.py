#!/usr/bin/env python3
"""Verify imported files including large binary meshes before running the simulation build."""
import hashlib
import json
import sys
from pathlib import Path
root = Path(sys.argv[1])
manifest = json.loads((root / "manifest.json").read_text())
if not isinstance(manifest, dict) or not manifest:
    raise SystemExit("Empty simulation manifest")
actual = {p.relative_to(root).as_posix() for p in root.rglob("*")
          if p.is_file() and p != root / "manifest.json"}
if actual != set(manifest):
    raise SystemExit("Simulation bundle differs from manifest: missing=" + str(sorted(set(manifest)-actual)) +
                     " extra=" + str(sorted(actual-set(manifest))))
for name, expected in manifest.items():
    p = root / name
    if p.is_symlink() or not p.resolve().is_relative_to(root.resolve()):
        raise SystemExit("Unsafe bundle path: " + name)
    if hashlib.sha256(p.read_bytes()).hexdigest() != expected:
        raise SystemExit("Simulation file checksum mismatch: " + name)
print("Verified", len(manifest), "simulation files")
