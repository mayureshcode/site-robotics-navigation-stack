# Raspberry Pi 5 commissioning v3

Use ROS 2 Jazzy on Linux ARM64. Start with motor power isolated in hardware preview. No driver or simulated safety input is included. The dashboard starts with software stop asserted and Nav2 activation is manual. The operator procedure, validation gates and patrol instructions are in PI5_V3_GUIDE.md in the handover package or under docs/ in the repository.

## 1. Build the handover once

On a build host with Git, Python 3, PyYAML, Docker Buildx and ARM64 support, run from a clean checkout. The output folder must be new.

```bash
git switch feat/pi5-hardware-commissioning-v3
git rev-parse HEAD
bash scripts/package_pi5.sh "$HOME/SiteRobotics-Pi5-v3"
```

The script uses the committed source, runs an isolated synthetic startup and shutdown check, then exports the image and public templates. Transfer the complete output folder privately to the Pi. Do not send the temporary smoke configuration. To inspect only the public template tree on any development host, run `python3 deploy/pi5/prepare_config.py bundle . /tmp/niihan-reference` with a new destination.

## 2. Install or upgrade

Use 64-bit Ubuntu 24.04 on the Pi with Docker Engine, Compose v2, Python 3, `python3-yaml`, gzip and SSH. Run commands inside the delivered folder with a commissioning account that can use Docker and sudo. Check `SOURCE_REVISION.txt` against the intended commit.

- Fresh installation — run `bash manage.sh install`. It checks the archive checksum and architecture, loads the image, creates credentials and populates missing templates.
- Upgrade — stop the earlier service first. Keep a private backup of its complete folder, including the old archive. Copy its `config/`, `credentials/` and `data/` into the new folder preserving owners, modes and hidden files. Carry forward the site domain and environment ID. Do not replace the new Compose file. For v1 five-file tuning, run `bash manage.sh install --migrate`. For a v2 upgrade, run `bash manage.sh install`.
- The migration saves original odometry, sensor and Nav2 files under `pi5-v1-backup/`, moves sensor topics into `topics.yaml` and moves the Nav2 overlay to `nav2/nav2.yaml`. It preserves the existing odometry mode. Review overrides formerly supplied via Compose, including the raw cloud and navigation scan.
- For a manually edited Rev2 installation, compare the existing site files with `reference_config/` offline. Conflicting layouts require manual reconciliation. Retain measured GLIM and model files. Transfer supported node and navigation values only. Keep drive_enabled false. A legacy profile without operating_mode defaults to preview. Restore matched credentials if the digest check fails. An existing GLIM directory is never filled with example data.
- Roll back by stopping v3 and restoring the verified previous image and its matching backup as a set. Never run both stacks on the same ROS domain.

## 3. Provide verified hardware data

Complete this on the host under `config/`. Use the read-only mount as the container's input. Never patch the installed Python files.

1. Supply a measured `robot/robot_model.urdf.xacro`. The `.example` file contains invalid placeholders on purpose. You may select a trusted plain URDF under the same folder with `NIIHAN_MODEL_FILE=robot_model.urdf` in the deployment folder's private `.env`. Xacro files are trusted code. The fixed joints must be `base_footprint → base_link` and `base_link → unitree_l2_link` and `base_link → imu_link`, with explicit XYZ in metres and roll, pitch, yaw in radians.
2. Set all four measured extents in `tuning/robot_params.yaml`. Provide calibrated GLIM JSON in `glim/`, including `T_lidar_imu` as the pose of the IMU in LiDAR coordinates, ordered x, y, z, qx, qy, qz, qw. The loader compares translation and rotation matrix elements within 0.001. Confirm the actual sensor frames, scale, timestamps and time offsets independently.
3. Set external driver topics in `topics.yaml`. Disable external TF and /odom publishing by the drive and sensor drivers. The Pi requires a dedicated ROS domain. Keep all hardware publishers on the same host with matching `ROS_DOMAIN_ID` (default 190), discovery range LOCALHOST, system time and compatible QoS. The drive must still supply raw wheel feedback.
4. Replace `site_identity.txt` with a stable site and calibration manifest. Keep the previous identity and environment for an unchanged, verified saved map. Set a fresh `NIIHAN_ENVIRONMENT_ID` in `.env` whenever the site or calibration changes. Preserve old checkpoints. Confirm the actual dimensions and sensor calibration before setting `measurements_verified: true` in `ros_nodes.yaml`. This acknowledgement cannot enable motion.

## 4. Start and inspect in hardware preview

```bash
bash manage.sh start
bash manage.sh status
docker compose exec navigation-preview bash
source /opt/ros/jazzy/setup.bash
source /opt/niihan/scripts/environment.sh
source /opt/niihan/install/local_setup.bash
ros2 param get /lio_tf_filter mode
ros2 node info /local_ekf
ros2 topic info /odom --verbose
ros2 topic info /tf_static --verbose
ros2 topic info /niihan/drive/cmd_vel --verbose
ros2 lifecycle get /controller_server
exit
```

Use the EKF command only in EKF mode. Expect one /odom publisher from `lio_tf_filter`, only the model publisher on /tf_static and zero physical command publishers from this stack. An absent physical topic is expected in preview when no driver is present. Commissioning instead requires one gateway publisher and an external Twist subscriber. Confirm both fusion inputs, filtered output and /odom show fresh messages with `ros2 topic hz` and `ros2 topic echo --once` using the configured topics. Subscriptions alone do not prove fusion. Check the map to odom and odom to both base transforms, dashboard health, initial pose, geofence and faults. Inspect the validation record before any lifecycle transitions.

`mode:=auto` uses the verified current checkpoint if present. Otherwise it starts mapping. A saved map requires a matching site identity and initial pose. Checkpoints are explicit. A startup banner only reports configuration acceptance.

## 5. Tune without rebuilding

Stop with `bash manage.sh stop`, edit the host files, then run `bash manage.sh start` and `bash manage.sh status`. For example, change `FollowPath.desired_linear_vel` to 0.15 in `config/nav2/nav2.yaml` and verify the controller parameter after configuration. See TUNING.md for the modes and protected fields. Leave credentials, map data and safety constraints intact. The runtime user is 10001. Vim-tiny is available for diagnostics.

## Dashboard from the engineer's PC

Both devices must be on the same reachable LAN. The dashboard and API intentionally listen only on Pi loopback. In a PC terminal (OpenSSH client), substitute the Pi account and actual IP.

```bash
ssh -N -o ExitOnForwardFailure=yes -L 8080:127.0.0.1:8080 -L 8081:127.0.0.1:8081 piuser@192.168.1.105
```

Leave this connection open and browse to http://localhost:8080. On the Pi run `bash manage.sh token`, privately copy the observer token, select **Read-only observer** in the dashboard and authenticate. Do not share the token publicly. No ROS/Docker installation is needed on the PC. The SSH tunnel encrypts both browser streams. Do not open ports 8080/8081 to the LAN or internet. If the PC cannot reach the Pi, check SSH, IP addresses, and Wi-Fi client isolation. 3D rendering may need internet/CDN access. The 2D planner is designed to remain available without it.
