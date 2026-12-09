# Release gates (all pending unless evidence is recorded)

1. Offline tests and package dependency audit; clean Jazzy build with pinned GLIM CPU dependencies.
2. External I/O contract: one TF owner per transform, calibrated LiDAR/IMU extrinsics, timestamps/QoS, independent motor feedback and watchdog. No Gazebo requirement in core.
3. Unified command path: verify actual ROS graph and all manual/navigation/recovery commands, stale source/monitor detection, fault reset and no unintended motion. Preview does not enable actuators.
4. Collision protection: measure actual footprint, swept rotation, sensor blind spots, braking and latency. Test forward/reverse/turning, narrow doors, stationary walls, crossing obstacles and partial/fully blocked routes. Do not use unvalidated dimensions for physical motion.
5. Mission policy: wait, confirm clearance, resume, bounded replan, safe abort, cancellation. Distinguish transient blockage from localization/sensor failure. Verify both Nav2 action types; current through-poses recovery includes Spin, pending review.
6. Localization: fresh map/odom TF, map drift, saved localization validity and false-arrival checks; validate geofence on both costmaps. No unknown-space autonomous navigation without an explicitly reviewed exploration profile.
7. Same code in separate seaport and hospital test harnesses, with recorded SHA/configuration/ROS bags, collision and mission results. Test repeated starts, dropouts, controller/monitor failure, e-stop, container crash, communication loss.
8. Reproducible container build and resource verification for target CPU architecture. Client must independently validate physical braking, e-stop, mechanical stability and sensor coverage. No autonomous stairs.

No release tag or deployment approval until all applicable gates pass. Static source checks are not runtime evidence.
