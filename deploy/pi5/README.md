# Raspberry Pi 5 — stationary hardware integration candidate

This is a CPU-only Linux ARM64 ROS 2 Jazzy preview. Physical drive is hard-disabled; no motor driver, simulator or device passthrough is included. Do not connect an energized drive to preview command topics. Mapping, localization and Nav2 require calibrated external sensor streams. The supplied GLIM configuration is a reference, not physical calibration. Nav2 deliberately does not auto-activate. This is not a production or safety-certified release.

## Pi setup
Use a 64-bit Ubuntu 24.04 host, Docker Engine with the Compose v2 plugin, Python 3, gzip and OpenSSH server. The commissioning account must be able to run Docker and sudo for volume ownership; Docker access is effectively root access. Install SSH using the distribution's package manager if needed (`sudo apt install openssh-server`, `sudo systemctl enable --now ssh`). Keep SSH authenticated and restricted to trusted clients; verify the host key on first connection. Copy the entire generated handover folder to the Pi. Do not copy credentials from another site.

Run in that folder:
```bash
bash manage.sh install
bash manage.sh start
bash manage.sh status
```
The installer validates the image checksum and architecture, creates private per-site credentials, and prepares persistent data. It does not install drivers or Docker. Keep this directory private and back up data separately. An unhealthy container is expected until the required sensor and safety inputs are present; do not bypass these checks. The container logs are bounded. Maps are not automatically saved by the hardened stack; use the supported checkpoint workflow only after calibration. When site/calibration changes, update the identity manifest and use a new environment_id in compose.yaml. Stop before editing configuration.

## Tuning after installation

Edit the five YAML files under `config/tuning/` on the Pi. Run `bash manage.sh stop` before changes and `bash manage.sh start` followed by `bash manage.sh status` afterward. New installations default to `ekf` (GLIM + wheel odometry) for stationary integration evaluation. Existing installations preserve their tuning; if required, select `mode: ekf` in `config/tuning/odometry.yaml`. Both odometry inputs must be fresh. Use `glim` for regression comparison. Keep physical motion disabled. Review TUNING.md and ODOMETRY_VALIDATION.md in the handover folder.

Older packages may contain an empty extension list. Keep your calibrated GLIM files and set `glim_ros.extension_modules` in `config/glim/config_ros.json` to `["librviz_viewer.so"]`. This enables the headless ROS outputs. Install preserves existing files.

## Dashboard from the engineer's PC
Both devices must be on the same reachable LAN. The dashboard and API intentionally listen only on Pi loopback. In a PC terminal (OpenSSH client), substitute the Pi account and actual IP:
```bash
ssh -N -o ExitOnForwardFailure=yes -L 8080:127.0.0.1:8080 -L 8081:127.0.0.1:8081 piuser@192.168.1.105
```
Leave this connection open and browse to http://localhost:8080. On the Pi run `bash manage.sh token`, privately copy the observer token, select **Read-only observer** in the dashboard and authenticate. Do not share the token publicly. No ROS/Docker installation is needed on the PC. The SSH tunnel encrypts both browser streams; do not open ports 8080/8081 to the LAN or internet. If the PC cannot reach the Pi, check SSH, IP addresses, and Wi-Fi client isolation. 3D rendering may need internet/CDN access; the 2D planner is designed to remain available without it.

## Initial validation
Check container logs, dashboard connection, health faults, sensor streams, time synchronization, map and pose. Hardware clock is used (no /clock). Keep physical movement disabled. Connect calibrated ROS 2 Jazzy publishers on the Pi in ROS_DOMAIN_ID=190 with ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (match domain if customized). Hardware drivers are separate and must supply PointCloud2 /niihan/raw/lidar/points, Imu /niihan/imu/data, wheel Odometry /niihan/wheel/odom, correct TF and safety/drive health. Do not fabricate safety signals. Confirm sensor frame names, extrinsics, timing, battery, cliff and permitted-drive interfaces with hardware team. No automatic actuator enable, geofence approval, physical reset or Nav2 activation is performed by these scripts. Integration tests involving physical movement require a separately reviewed driver and independent E-stop, braking and safety commissioning.

Stop with `bash manage.sh stop`. Persistent maps/API state remain under data/. Before a new deployment, retain a verified backup of data and credentials; do not overwrite a running release. The image smoke check on the build host verifies packages, not Pi performance or complete runtime behavior.
