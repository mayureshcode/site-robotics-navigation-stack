#!/usr/bin/env bash
# Existing hospital recorder; expects an explicitly approved current map/route.
set -eo pipefail
test -f /opt/site-sim/vendor/recorder/scenario_controller.py
cd /opt/site-sim/vendor/recorder
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
export ROS_DOMAIN_ID=190 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec python3 scenario_controller.py "$@"
