# CPU-only, amd64/arm64 Jazzy integration preview. External I/O and physical commissioning excluded.
ARG ROS_BASE=ros:jazzy-ros-base-noble
FROM ${ROS_BASE} AS dependencies
SHELL ["/bin/bash","-o","pipefail","-c"]
RUN case "$(dpkg --print-architecture)" in amd64|arm64) true ;; *) false ;; esac && \
    apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git pkg-config ca-certificates tini vim-tiny \
      python3-vcstool python3-colcon-common-extensions python3-pytest \
      python3-numpy python3-scipy python3-yaml python3-opencv \
      python3-serial python3-websockets python3-aiohttp \
      libeigen3-dev libboost-all-dev libopencv-dev libmetis-dev libfmt-dev libspdlog-dev libomp-dev \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-robot-localization \
      ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-cv-bridge ros-jazzy-sensor-msgs-py \
      && rm -rf /var/lib/apt/lists/*
FROM dependencies AS build
WORKDIR /opt/niihan
ARG NIIHAN_BUILD_JOBS=2
COPY dependencies.repos ./
COPY scripts/platform.sh scripts/environment.sh scripts/build_dependencies.sh scripts/
RUN source /opt/ros/jazzy/setup.bash && \
    NIIHAN_BUILD_JOBS="$NIIHAN_BUILD_JOBS" bash scripts/build_dependencies.sh
COPY scripts/ scripts/
COPY src/ src/
COPY tests/ tests/
COPY deploy/pi5/ deploy/pi5/
COPY Dockerfile ./
RUN bash scripts/verify_offline.sh
RUN source /opt/ros/jazzy/setup.bash && vcs import . < dependencies.repos
RUN source /opt/ros/jazzy/setup.bash && source scripts/environment.sh && \
    colcon build --merge-install --parallel-workers 1 \
      --packages-select glim glim_ros niihan_description niihan_bringup niihan_dashboard niihan_slam \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_WITH_CUDA=OFF -DBUILD_WITH_VIEWER=OFF \
       -DBUILD_WITH_MARCH_NATIVE=OFF -DBUILD_TESTING=OFF
FROM dependencies AS runtime
WORKDIR /opt/niihan
COPY --from=build /opt/niihan/install/ install/
COPY --from=build /opt/niihan/.deps/jazzy/install/ .deps/jazzy/install/
COPY scripts/environment.sh scripts/run_industrial_preview.sh scripts/measure_odometry.py scripts/
RUN groupadd -g 10001 niihan && useradd -u 10001 -g niihan -m niihan && \
    mkdir -p /data /config && chown niihan:niihan /data
RUN test -f install/share/niihan_dashboard/web/js/dashboard.js && \
    test -f install/share/niihan_description/urdf/robot_model.urdf.xacro.example && \
    test -f install/share/niihan_slam/tuning/ekf.yaml && \
    test -n "$(find /opt/niihan/install -name librviz_viewer.so -print -quit)"
EXPOSE 8080 8081
USER 10001:10001
ENV PYTHONUNBUFFERED=1 NIIHAN_API_STATE_DIR=/data/api NIIHAN_API_SECURITY_CONFIG=/config/security.json
STOPSIGNAL SIGINT
HEALTHCHECK --interval=15s --timeout=12s --start-period=60s --retries=3 CMD bash -c 'source /opt/ros/jazzy/setup.bash; source /opt/niihan/scripts/environment.sh; source /opt/niihan/install/local_setup.bash; timeout 8s ros2 topic echo /niihan/health --once --full-length | grep -q "\"ready\": true"'
ENTRYPOINT ["/usr/bin/tini","-g","--","/bin/bash","/opt/niihan/scripts/run_industrial_preview.sh"]
CMD ["use_sim_time:=true","mode:=mapping","environment_id:=commissioning","glim_config_dir:=/config/glim","site_identity_file:=/config/site_identity.txt","map_directory:=/data/maps","navigation_scan_topic:=/niihan/navigation/scan"]
