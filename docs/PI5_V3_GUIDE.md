# Pi 5 commissioning and waypoint patrol

**Start in preview with motor power isolated.** This branch is a software candidate for bench validation. No physical robot has been commissioned by these tests. The navigation stack talks to the external drive over ROS 2. It needs no motor model, serial number or firmware changes.

## 1. Choose the mode

| Deployment | What the operator can do | Where commands go |
|---|---|---|
| Simulation | Test manual control, maps and patrol using the simulation operator | Existing simulation gateway and adapter only |
| Hardware preview, the default | Observe real sensor data, mapping, localization, odometry and diagnostics | Preview topic only |
| Hardware commissioning | Acquire control and request supervised manual motion after all checks. AUTO has a separate approval. | Protected gateway to external drive. Zero commands while inhibited |

First build the v3 package using the installation README in deploy/pi5. Install the new image once. Keep your site configuration, private credentials, measured model, site identity, maps and data on the Pi. Follow the migration instructions before switching versions. An old v2 image cannot run this feature.

From the package directory on the Pi, use the following commands with your verified calibration and configuration.

```bash
bash manage.sh start
bash manage.sh status
bash manage.sh token
```

Use the SSH port forwarding command printed at startup on your computer. Open http://localhost:8080 and choose **Read-only observer**. Keep the token private. The dashboard and supervisor can run with missing sensors. The deployment still rejects an unverified model, missing credentials, invalid YAML, duplicate profile keys and conflicting topics. A healthy container indicates service availability only.

## 2. Check the independent drive interface

Use a dedicated, trusted ROS domain on the same Pi. The default domain is 190 with LOCALHOST discovery and system time. Confirm the drive container uses compatible networking, clocks, rates and QoS. Keep untrusted ROS publishers out. ROS node names and graph checks alone cannot authenticate a driver.

| Default ROS topic | Type | Expected owner or behavior |
|---|---|---|
| /niihan/drive/cmd_vel | geometry_msgs/msg/Twist | Only motion_gateway publishes here in commissioning. The drive subscribes. Forward x in m/s, yaw z in rad/s. |
| /niihan/wheel/odom | nav_msgs/msg/Odometry | One driver publisher. Parent odom, child base_nav or base_footprint at the same origin. Supply body-frame velocity and increasing system timestamps. |
| /niihan/drive/healthy | std_msgs/msg/Bool | Drive publishes fresh true while healthy. |
| /niihan/safety/drive_permitted | std_msgs/msg/Bool | Independent safety source publishes permission. A false value or age over 0.30 s inhibits motion. |
| /cliff/status | std_msgs/msg/String | The real cliff detector must report SAFE and stay fresh. |
| /niihan/e_stop | std_msgs/msg/Bool | Dashboard owns the latched software stop. Independent hardware stop must cut motion outside ROS and withdraw permission. |

Set supported input remaps in `config/topics.yaml`. Keep command and safety control routes protected. Verify LiDAR frame `unitree_l2_link`, IMU frame `imu_link`, projected scan frame `base_nav` and their measured transforms. The driver must not publish the stack's /odom or competing TF. Confirm exactly one external wheel publisher even when using GLIM-only mode. Unstamped messages use local receipt time.

Before physical tests, confirm that the external drive independently stops on lost commands, enforces physical E-stop and cannot resume a previous command after reset. Check velocity signs, units, braking distance under load, measured footprint, clearances and the site stop procedure with the drive engineer. Do not publish synthetic health, stop or permission values. The existing software speed caps, acceleration limits and approach margin are engineering limits, not measured stopping performance. Increase clearance or lower speeds wherever field measurements require it. Leave motor power isolated while any of these checks are open.

## 3. Configure supervised operation

After the site review, stop the service. Edit only the following keys in `config/bringup/hardware_pi5.yaml`. Keep the existing profile, clock and limits. Legacy files can add the first two keys.

```yaml
operating_mode: hardware_commissioning
autonomy_validated: false
drive_enabled: false
```

The last field prohibits automatic startup enable. It stays false even during commissioning. To roll back to observation, choose `hardware_preview` and keep both flags false. Restart after changing host files. Never run two versions together.

```bash
bash manage.sh start
bash manage.sh status
bash manage.sh token operator
```

Select **Commissioning operator**, authenticate, and choose **Acquire control**. Confirm the physical commissioning banner. The same private operator principal is used with a separate server mode check. The observer cannot acquire control. Verify health, raw wheel feedback, drive subscriber, pose and safety permission. Confirm the displayed odometry mode. Fresh installations default to EKF. Existing installations retain their selected mode.

When valid sensors, localization and map are available, keep the robot stopped and activate Nav2 on the Pi.

```bash
bash manage.sh activate-nav2
```

Check for active lifecycle states and **NAV2: READY**. The ROS graph can report missing Nav2 publishers until activation. This command cannot arm the drive.

## 4. Map the site

1. With no saved checkpoint, the Pi starts mapping. Open **2D NAV MAP** and choose **FIT MAP**. Confirm the displayed position and heading against the site. A saved checkpoint selects localization instead. Supply a verified initial pose on /initialpose in the map frame if needed and check that registration is accepted.
2. With software stop asserted, select **CREATE GEOFENCE**, mark the approved boundary on the matching map and choose **FINISH GEOFENCE**. Keep the robot and planned route inside with enough stopping clearance. Select **Approve map policy**. If the observed area cannot support a safe boundary, stay disarmed.
3. After the site engineer authorizes the test, verify **MANUAL**, a stationary robot, valid feedback and an unobstructed test area. Clear the software stop only after checking the independent stop. Wait for current interlocks. Choose **Reset hardware fault** to clear the startup latch. Check **ready_for_commissioning**, then **Arm physical drive** and confirm. Arming sends no movement request. A fresh joystick action is required.
4. Under supervision, use short manual inputs within the approved area. Check movement direction, wheel response, map alignment and stopping before extending the route. Stop and disarm before changing an approved boundary. Never use waypoint mode to explore unknown areas.
5. Stop, select **Disarm and stop** and verify stationary feedback. Save on the Pi with `bash manage.sh save-map`. Check the service result for success and the dashboard for **SAVED**. Preserve the site identity and data volume. For a different site, use a new environment ID and its own verified configuration.

## 5. Run a waypoint patrol

Leave AUTO disabled until the site engineer validates manual stopping, interlocks, localization, geofence, obstacle response and the planned route. Only after that review may the engineer set `autonomy_validated: true` in the commissioning profile and restart. Startup is disarmed again. This setting records an operator decision. It is not proof of safety.

1. Verify the current map, location and Nav2 status. Acquire control and confirm the boundary with software stop asserted.
2. Select **ADD WAYPOINT** and click reachable free-space positions in order. Select the button again to leave edit mode. Check clearance on the return route as well. Choose **WRITE MISSION**.
3. Select **Once** for an initial supervised trial. **Total cycles** counts complete passes, including the first. **Continuous** repeats until stopped or interrupted.
4. Complete the manual reset and arm sequence above, select **AUTO**, and choose **START MISSION**. Watch the active waypoint and cycle counter. Each return to waypoint 1 uses a newly checked Nav2 goal after verified arrival and any required capture.
5. **Pause** waits for Nav2 cancellation. **Resume** rechecks and continues the current waypoint. During arrival or capture verification use **Cancel mission** if needed. At the end, **Disarm and stop** and release control. Continuous patrol requires an active supervising session.

## If motion is blocked

| Display or symptom | What to verify |
|---|---|
| Waiting for prerequisites | Check drive, wheel, cliff, safety permission, clocks, map, sensor frames, TF and graph diagnostics. Resolve any duplicate publishers. |
| Control or policy blocked | Check ownership, pose, Nav2, approved map and software stop. The control heartbeat is gated until these are valid. |
| Command timeout | Check the arbiter, collision monitor, command rate and gateway load. Keep watchdog limits intact. |
| Emergency stopped or fault latched | Verify an actual stop and resolve the cause. Recheck hardware permission, map and ownership. Clear software stop, reset the guard while idle, then explicitly arm again. |
| Communication lost | Use the independent hardware stop if motion is uncertain. Verify the external watchdog, reconnect and inspect live state. |

A fault terminates the running mission. Write and start a new mission deliberately after recovery. Restarting the container, loading a plan or restoring sensor data never grants motion authorization.
