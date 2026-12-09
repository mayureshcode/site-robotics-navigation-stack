# Site Robotics Navigation Stack — integration preview

**NOT a client-ready release.** Extracted from the audited core MOU revision, with a dedicated motion-disabled navigation preview. The original repositories and simulation environments are not modified or shipped. No physical drive output is enabled in this preview. Do not attach an actuator to any internal or preview command topic.

## What is included
- GLIM integration, map projection, saved localization and TF relay; GLIM itself is a separately pinned upstream dependency.
- Nav2 configuration and recovery behaviour trees; Jazzy runtime packages must be installed and compatibility tested.
- Command arbitration, sensor adapter, health supervisor and motion gateway, plus existing mission/dashboard source.
- The preview routes smoothed navigation, manual and recovery commands through a common collision monitor before the disabled gateway.
- Original software license and upstream notices; legacy scope/commissioning documents are historical references, not current deployment instructions.

## Not included / not proven
Gazebo, worlds, meshes, legacy STM32 firmware, motor drivers, training data, stair traversal and hardware safety certification. Existing single-stop monitor is retained for regression comparison; three-zone motion-dependent collision protection and bounded obstacle recovery are not yet implemented/validated in this extraction. The default source footprint and GLIM extrinsics are simulation examples, not physical calibration.

## First checks
Run `bash scripts/verify_offline.sh` from the repository root. Then resolve pinned GLIM CPU dependencies against ROS 2 Jazzy. Do not overlay the original Humble Nav2/TF2 source pins. Record exact resolved versions before building. A build or launch has not been run by the extraction script.

The preview entry point is `ros2 launch niihan_slam navigation_preview.launch.py`. It requires `glim_config_dir` and `site_identity_file`. Provide the site/calibration identity file, external TF and sensor adapters; use `use_sim_time:=true` only with a simulator or bag clock. The disabled gateway publishes to `/niihan/preview/drive/cmd_vel`, not to the physical controller. See `docs/RELEASE_GATES.md`.

## Source provenance
See `SOURCE_PROVENANCE.json` for the immutable source revision and original upstream Git pins. The `dependencies.repos` file contains the GLIM pins only; GTSAM and gtsam_points pins are recorded separately. Dependency build/install is a separate milestone.
