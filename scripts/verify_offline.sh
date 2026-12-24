#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD/src/niihan_bringup:$PWD/src/niihan_slam:$PWD/src/niihan_description:$PWD/src/niihan_dashboard${PYTHONPATH:+:$PYTHONPATH}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 -m pytest -q tests/odometry/ src/niihan_bringup/test/test_contracts.py src/niihan_slam/test/test_grid.py src/niihan_slam/test/test_map_store.py tests/test_navigation_timing.py tests/test_preview_contract.py src/niihan_dashboard/test/test_industrial_api.py src/niihan_dashboard/test/test_no_go_zones.py src/niihan_bringup/test/test_spatial_policy.py src/niihan_bringup/test/test_deployment_guard.py
