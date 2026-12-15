#!/usr/bin/env bash
# Explicit simulation-only lifecycle activation; never arms or clears the stop.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
test "$ROS_DOMAIN_ID" = 190
test "$ROS_AUTOMATIC_DISCOVERY_RANGE" = LOCALHOST
timeout 10s ros2 topic echo /clock --once >/dev/null
timeout 10s ros2 topic echo /map --once --qos-reliability best_effort >/dev/null
timeout 120s ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}"
for node in controller_server planner_server bt_navigator collision_monitor; do
  timeout 8s ros2 lifecycle get "/$node"
done
echo "Review lifecycle results. Approve the current map and boundary in the authenticated dashboard before motion."
