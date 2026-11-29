# ============================================================
# Stage 0: Base
# ============================================================
FROM ros:jazzy

# ============================================================
# Stage 1: Mirror + Locale + Timezone
# ============================================================
# (An earlier mirror rewrite here had no replacement text, so sed rejected it and `|| true` hid the
# error. It changed nothing and is removed. To use a mirror, add
#   sed -i 's|http://archive.ubuntu.com/ubuntu/|<mirror URL>|' /etc/apt/sources.list.d/ubuntu.sources)
RUN sed -i 's/^Suites: noble$/Suites: noble noble-updates noble-security/' \
    /etc/apt/sources.list.d/ubuntu.sources || true

RUN apt-get update && apt-get install -y locales tzdata && \
    locale-gen en_US.UTF-8 && \
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 && \
    ln -fs /usr/share/zoneinfo/UTC /etc/localtime && \
    dpkg-reconfigure --frontend noninteractive tzdata

ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8
ENV DEBIAN_FRONTEND=noninteractive

# NOTE: This image runs on NumPy 2.x image-wide.
# rosys (via nicegui) requires numpy>=1.26 with no upper bound, and
# opencv-python-headless>=4.12 hard-requires numpy>=2,<2.3 — so numpy<2 is
# not an option once rosys is present. The cost is that the apt-prebuilt
# cv_bridge is compiled against NumPy 1.x and would crash under NumPy 2;
# we therefore rebuild cv_bridge (vision_opencv) from source in Stage 10,
# after numpy 2 is installed, and remove the apt build so it can't shadow it.

# ============================================================
# Stage 2: Third-party APT Repositories
# ============================================================

# 2.1 OSRF Gazebo repo
RUN curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
      -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
      http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
      > /etc/apt/sources.list.d/gazebo-stable.list

# 2.2 L-CAS repo
RUN mkdir -p /usr/share/keyrings && \
    curl -fsSL https://lcas.lincoln.ac.uk/apt/repo_signing.key | \
    gpg --dearmor -o /usr/share/keyrings/lcas-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/lcas-keyring.gpg] \
      https://lcas.lincoln.ac.uk/apt/lcas noble lcas" \
      > /etc/apt/sources.list.d/lcas.list

# 2.3 Force HTTPS for ROS2 packages repo + apt retry hardening
RUN find /etc/apt/sources.list.d/ -name "*.list" -exec \
      sed -i 's|http://packages.ros.org/ros2/ubuntu|https://packages.ros.org/ros2/ubuntu|g' {} \; 2>/dev/null || true && \
    echo 'Acquire::Retries "10";'         >  /etc/apt/apt.conf.d/80retries && \
    echo 'Acquire::http::Timeout "120";'  >> /etc/apt/apt.conf.d/80retries && \
    echo 'Acquire::https::Timeout "120";' >> /etc/apt/apt.conf.d/80retries

# ============================================================
# Stage 3: System & ROS Binary Dependencies
# ============================================================

# 3.1 Base system tools

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
      wget ca-certificates unzip git \
      python3-pip python3-rosdep \
      curl gnupg2 \
      libusb-1.0-0-dev \
      usbutils \
      libgl1 \
      libegl1 \
      nano \
      htop \
      libxcb-shape0 \
      libgles2 \
    || (apt-get update && apt-get install -y --no-install-recommends \
      wget ca-certificates unzip git python3-pip python3-rosdep \
      curl gnupg2 libusb-1.0-0-dev usbutils libgl1 libegl1 nano htop \
      libxcb-shape0 libgles2) && \
    apt-get clean && rm -rf /var/lib/apt/lists/*


# 3.2 ROS Jazzy binaries (with retries)
#     NOTE: ros-jazzy-fields2cover intentionally excluded here —
#     we build from source with BUILD_PYTHON=ON in Stage 3.5 instead.
#     NOTE: ros-jazzy-cv-bridge intentionally NOT installed here —
#     it is built from source in Stage 10 against NumPy 2.
#     NOTE: ros2_medkit (msgs/fault-manager/diagnostic-bridge/log-bridge/
#     gateway) is rosdistro-released for Jazzy, so it's apt-installed here
#     rather than pin-cloned like sentor below. diagnostic-aggregator is
#     kept installed alongside it, not replaced by it — ros2_medkit_diagnostic_bridge
#     only sees STALE faults when pointed at the aggregator's /diagnostics_agg
#     output, not raw /diagnostics, so the two are complementary.
#     NOTE: ros2_pulse (LD_PRELOAD topic-rate / node-liveness probe, pulse_bridge,
#     pulse-check) is rosdistro-released for Jazzy (0.7.0-1), so it is apt-installed
#     here like ros2_medkit. Install only: nothing preloads it. Enable per process with
#     LD_PRELOAD=$(ros2 pkg prefix ros2_pulse)/lib/libros2_pulse.so
RUN for i in 1 2 3 4 5; do \
      apt-get update && \
      apt-get install -y --fix-missing --no-install-recommends \
        libinput-bin \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-amcl \
        ros-jazzy-nav2-bringup \
        ros-jazzy-nav2-behavior-tree \
        ros-jazzy-nav2-bt-navigator \
        ros-jazzy-septentrio-gnss-driver \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-rtcm-msgs \
        ros-jazzy-ntrip-client \
        ros-jazzy-nmea-msgs \
        ros-jazzy-libcurl-vendor \
        ros-jazzy-topic-tools \
        ros-jazzy-usb-cam \
        ros-jazzy-image-transport \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-tf2-geometry-msgs \
        ros-jazzy-tf-transformations \
        ros-jazzy-interactive-markers \
        ros-jazzy-control-msgs \
        ros-jazzy-controller-manager-msgs \
        ros-jazzy-diagnostic-aggregator \
        ros-jazzy-ros2-medkit-msgs \
        ros-jazzy-ros2-medkit-fault-manager \
        ros-jazzy-ros2-medkit-diagnostic-bridge \
        ros-jazzy-ros2-medkit-log-bridge \
        ros-jazzy-ros2-medkit-gateway \
        ros-jazzy-ros2-pulse \
        ros-jazzy-rviz2 \
        python3-sympy \
        python3-fonttools \
        python3-ufolib2 \
        ros-jazzy-web-video-server \
        python3-matplotlib \
        python3-serial python3-requests python3-yaml && \
      break || { [ "$i" -lt 5 ] || exit 1; \
        echo "Stage 3.2 attempt $i failed, retrying in 15s..."; sleep 15; }; \
    done && \
    apt-get clean && rm -rf /var/lib/apt/lists/*

# ============================================================
# Stage 3.5: Fields2Cover — build from source with Python bindings
# ============================================================
RUN apt-get update && \
    apt --fix-broken install -y && \
    apt-get install -y --no-install-recommends \
      cmake \
      libgdal-dev \
      libeigen3-dev \
      libboost-all-dev \
      libtbb-dev \
      swig \
      python3-dev && \
    apt-get clean && rm -rf /var/lib/apt/lists/*

ARG F2C_REF=v2.0.0

RUN git clone --depth 1 --branch ${F2C_REF} \
      https://github.com/Fields2Cover/Fields2Cover.git /opt/Fields2Cover && \
    cmake -S /opt/Fields2Cover -B /opt/Fields2Cover/build \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_PYTHON=ON \
      -DBUILD_TUTORIALS=OFF \
      -DBUILD_TESTS=OFF && \
    cmake --build /opt/Fields2Cover/build --parallel "$(nproc)" && \
    cmake --install /opt/Fields2Cover/build && \
    ldconfig && \
    SITE=$(python3 -c "import site; print(site.getsitepackages()[0])") && \
    find /opt/Fields2Cover/build -name "_fields2cover*.so" -exec cp {} "$SITE/" \; && \
    find /opt/Fields2Cover/build -name "fields2cover.py"  -exec cp {} "$SITE/" \; && \
    rm -rf /opt/Fields2Cover/build

# Smoke-test: make sure `import fields2cover` works
RUN python3 -c "import fields2cover as f2c; print('fields2cover OK:', f2c.__version__)"

# ============================================================
# Stage 4: Lizard (ESP32 devtools)
# ============================================================
ARG LIZARD_COMMIT=87ab4e198d3af2a274e60292ee204b722f939b5e
RUN GIT_TERMINAL_PROMPT=0 mkdir -p /root/.lizard && \
    cd /root/.lizard && \
    git init -q && \
    git fetch --depth 1 https://github.com/Agroecology-Lab/lizard "${LIZARD_COMMIT}" && \
    git checkout -q FETCH_HEAD && \
    cd - && \
    chmod +x /root/.lizard/espresso.py && \
    pip install --break-system-packages --ignore-installed --retries 10 \
      shapely \
      -r /root/.lizard/requirements.txt

# ============================================================
# Stage 5: Python Dependencies
# ============================================================

# 5.1 Project requirements.txt + headless OpenCV
#     opencv-python-headless 4.12.0.88 ships as a cp37-abi3 manylinux wheel
#     (no sdist build) and requires numpy>=2,<2.3 — fine now the image is on
#     numpy 2. Matches the opencv-contrib-python pin rosys carries.
#     IMPORTANT: requirements.txt must NOT pin numpy<2 anymore. If it still
#     contains `numpy<2.0.0`, change it to `numpy>=2,<2.3` or remove the line.
COPY requirements.txt /tmp/requirements.txt
RUN --mount=type=cache,target=/root/.cache/pip \
    pip install --break-system-packages --ignore-installed \
      --retries 10 --timeout 1000 \
      "opencv-python-headless==4.12.0.88" \
      -r /tmp/requirements.txt

# 5.1b Force numpy + scikit-image
# Pinned to numpy>=2,<2.3 to match the opencv-python-headless>=2,<2.3
# requirement pinned in 5.1 above. The previous "numpy<3.0.0" pin had no
# lower bound below 2.3, so pip could resolve numpy 2.3+ here and silently
# violate that constraint. Placed before Stage 10 so cv_bridge is built
# from source against this exact numpy version.
RUN pip install --break-system-packages --force-reinstall --ignore-installed \
      --no-cache-dir "numpy>=2,<2.3" scikit-image

# 5.2 CPU-only PyTorch + YOLOX
RUN --mount=type=cache,target=/root/.cache/pip \
    pip install --break-system-packages "transforms3d>=0.4.2" && \
    pip install --break-system-packages \
      torch torchvision --index-url https://download.pytorch.org/whl/cpu && \
    pip install --break-system-packages --no-deps yolox==0.3.0 && \
    pip install --break-system-packages \
      thop tqdm loguru ninja tabulate \
      nicegui pyserial pymongo networkx

# 5.2b optical_flow_ros (PMW3901 / PAA5100) Python dependencies
#      Not resolvable by rosdep (absent from its package.xml). numpy and
#      transforms3d are already satisfied above; pip leaves numpy 2.x as is.
#      pmw3901 1.0.0 requires spidev and imports gpiod (v2 API) and gpiodevice.
#      RPi.GPIO is not used by it or by optical_flow_ros. Pinned like the git
#      clones in Stage 8; bump deliberately.
RUN --mount=type=cache,target=/root/.cache/pip \
    pip install --break-system-packages \
      pmw3901==1.0.0 gpiod==2.5.0 gpiodevice==0.1.0

# 5.2c pymavlink for devkit_mavlink_bridge (rosdep key python3-pymavlink-pip is skipped in Stage 9)
RUN --mount=type=cache,target=/root/.cache/pip \
    pip install --break-system-packages pymavlink==2.4.50

# 5.3 YOLOX-Nano pretrained weights
# sha256 of the file the release served when this pin was added; the build fails if it changes.
ARG YOLOX_NANO_SHA256=cd28f55fbbc1829f99d9ac9b38a16d259a22889739c8728ea877610201feff7b
RUN mkdir -p /root/models && \
    wget -q -O /root/models/yolox_nano.pth \
      https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.pth && \
    echo "${YOLOX_NANO_SHA256}  /root/models/yolox_nano.pth" | sha256sum -c -

# 5.4 Forest3D — realistic field generation
# Pinned to an exact commit (was `-b feature/terrain-types-refactor`, a
# floating branch head) so a rebuild can't silently pick up upstream changes.
ARG FOREST3D_COMMIT=692ce1da79725f8101616a3adac8c79a493e9c12
RUN for i in 1 2 3 4 5; do \
      (mkdir -p src/forest3d && cd src/forest3d && git init -q && \
       GIT_TERMINAL_PROMPT=0 git fetch --depth 1 \
         https://github.com/unitsSpaceLab/Forest3D.git "${FOREST3D_COMMIT}" && \
       git checkout -q FETCH_HEAD) && break || \
      (rm -rf src/forest3d && \
       echo "Forest3D attempt $i failed, retrying in 15s..." && sleep 15); \
    done && \
    pip install --break-system-packages --no-cache-dir \
      src/forest3d && \
    rm -rf src/forest3d/.git

COPY docker/forest3d-models /workspace/models

# ============================================================
# Stage 6: Shell Environment
# ============================================================

COPY ./docker/bashrc /tmp/bashrc
RUN cat /tmp/bashrc >> /root/.bashrc && rm -f /tmp/bashrc

RUN mkdir -p /root/.rosys && echo '{}' > /root/.rosys/rosys.config.json

ENV PYTHONPATH="/root/.lizard:/workspace/install/lib/python3.12/site-packages"

# ENV MESA_GL_VERSION_OVERRIDE=3.3 commented out for testing, remove if no issues found

# ============================================================
# Stage 7: Workspace dir
# ============================================================

WORKDIR /workspace

# ============================================================
# Stage 8: Workspace — Git Clones (each repo has its own
#           retry loop so one failure does not skip the rest)
# ============================================================
# Placed BEFORE the local-source COPY (Stage 7.5) so that editing local code
# (devkit_driver/devkit_bringup/devkit_ui/devkit_simulation) does NOT invalidate
# this layer and force a re-clone of every external repo. Docker only
# invalidates a RUN layer if its own inputs change, and this stage's only
# input is EXTERNAL_CACHEBUST below — bump that (via `manage.py build +pull`)
# to force a fresh pull of just these repos, without a full --no-cache build.
ARG EXTERNAL_CACHEBUST=2

# Each repo pinned to an exact commit (resolved from the branch each was
# previously floating on) so a rebuild can't silently pick up upstream
# changes — same fetch+checkout pattern already used for Lizard in Stage 4.
# `manage.py build +pull` only refreshes the external cache; it does not advance
# pinned commits. To move a pin forward, change the relevant *_COMMIT default or
# supply its value with a build argument.
ARG UBLOX_DGNSS_COMMIT=17fd3c996132ab9377fe7a1e407118713c126581
ARG VISION_OPENCV_COMMIT=f5b738d9694f0cee5904440d03912fc249943f8a
ARG TOPOLOGICAL_NAVIGATION_COMMIT=25b0e2304e6d70f1a5a690cb77fd76c2c47da8f2
ARG CAATINGAROBOTICS_COMMIT=f917c7f97050ee6c895c0cebcb725953bc988fae
ARG FUSIONCORE_COMMIT=aa16bc3e3c1abbd71014d38f73a04dc6fa36cfb4
ARG VIRTUAL_MAIZE_FIELD_COMMIT=e525d70c3c73fcdfae9c77bb8e4ca03bf3377ac3
ARG SENTOR_COMMIT=93487502fb9b2645c75f79b9b9613c7e2650fd06
ARG ROS2GRAPH_EXPLORER_COMMIT=9a046bd851bbc02ef5efd38e6d38012f16ef9d5f
ARG ROS2GRAPHER_COMMIT=2d12258a6afc671e213b2ff7eb0e9a47ac151470
ARG OPTICAL_FLOW_ROS_COMMIT=423965e74a7282371ffaf1d0d2981895c561f0aa

# All repos clone in parallel; each retries 5x. Any failed clone fails the
# build (a missing repo breaks rosdep/colcon downstream anyway).
RUN pinclone() { \
      url="$1"; sha="$2"; dest="$3"; \
      for i in 1 2 3 4 5; do \
        mkdir -p "$dest" && ( cd "$dest" && git init -q && \
          GIT_TERMINAL_PROMPT=0 git fetch --depth 1 "$url" "$sha" && \
          git checkout -q FETCH_HEAD ) && return 0; \
        rm -rf "$dest"; \
        echo "pinclone $url@$sha attempt $i failed, retrying in 15s..."; sleep 15; \
      done; echo "FATAL: pinclone failed: $url@$sha -> $dest"; return 1; \
    }; \
    pids=""; \
    pinclone https://github.com/Agroecology-Lab/ublox_dgnss           "$UBLOX_DGNSS_COMMIT"           src/ublox_dgnss           & pids="$pids $!"; \
    pinclone https://github.com/ros-perception/vision_opencv.git      "$VISION_OPENCV_COMMIT"         src/vision_opencv         & pids="$pids $!"; \
    pinclone https://github.com/LCAS/topological_navigation           "$TOPOLOGICAL_NAVIGATION_COMMIT" src/topological_navigation & pids="$pids $!"; \
    pinclone https://github.com/samuk/caatingarobotics                "$CAATINGAROBOTICS_COMMIT"      src/caatingarobotics      & pids="$pids $!"; \
    pinclone https://github.com/manankharwar/fusioncore                "$FUSIONCORE_COMMIT"            src/fusioncore            & pids="$pids $!"; \
    pinclone https://github.com/FieldRobotEvent/virtual_maize_field    "$VIRTUAL_MAIZE_FIELD_COMMIT"   src/virtual_maize_field   & pids="$pids $!"; \
    pinclone https://github.com/LCAS/sentor                            "$SENTOR_COMMIT"                src/sentor                & pids="$pids $!"; \
    pinclone https://github.com/nilseuropa/ros2graph_explorer          "$ROS2GRAPH_EXPLORER_COMMIT"    src/ros2graph_explorer    & pids="$pids $!"; \
    pinclone https://github.com/Supull/ros2grapher.git                 "$ROS2GRAPHER_COMMIT"           src/ros2grapher           & pids="$pids $!"; \
    pinclone https://github.com/adityakamath/optical_flow_ros          "$OPTICAL_FLOW_ROS_COMMIT"      src/optical_flow_ros      & pids="$pids $!"; \
    rc=0; for p in $pids; do wait "$p" || rc=1; done; \
    test "$rc" = 0 && test -f src/vision_opencv/cv_bridge/package.xml

RUN sed -i 's/default_value="Test Rover"/default_value=""/' \
      src/ublox_dgnss/ublox_dgnss/launch/ublox_mb+r_rover.launch.py

# optical_flow_ros broadcasts odom -> base_link by default (publish_tf: true).
# FusionCore owns that transform (see devkit.yaml). The clone is left unpatched:
# devkit_bringup/config/optical_flow.yaml disables the duplicate at launch, so
# start the driver with `ros2 launch devkit_bringup optical_flow.launch.py`.


# ============================================================
# Stage 7.5: Workspace — Local Sources
# ============================================================
# Now AFTER the external clones (Stage 8). A local code edit only
# invalidates this layer and what follows (colcon build) — not the
# git-clone layer above, which stays cached.
COPY ./src/devkit_driver    ./src/devkit_driver
COPY ./src/devkit_bringup    ./src/devkit_bringup
COPY ./src/devkit_ui        ./src/devkit_ui
COPY ./src/devkit_f2c_planner  ./src/devkit_f2c_planner
COPY ./src/devkit_simulation   ./src/devkit_simulation
COPY ./src/devkit_mavlink_bridge ./src/devkit_mavlink_bridge

# devkit_simulation now lives in this repo (src/devkit_simulation, copied above).
# Drop the copy that ships inside caatingarobotics so colcon doesn't see two.
RUN rm -rf src/caatingarobotics/src/agro_robot_sim

# ============================================================
# Stage 9: rosdep — Automated Dependency Resolution
# ============================================================
RUN apt-get update && \
    apt-get install -y --fix-broken && \
    if [ ! -d /etc/ros/rosdep/sources.list.d ]; then rosdep init; fi && \
    rosdep update && \
    for i in 1 2 3 4 5; do \
      apt-get update && \
      rosdep install --from-paths src --ignore-src -y \
        --rosdistro jazzy \
        --skip-keys "\
          fusioncore \
          libopencv-dev \
          opencv-python-headless \
          PyQt5 PyQtWebEngine \
          ros-jazzy-cv-bridge \
          ros-jazzy-rqt-image-view \
          cv_bridge \
          image_geometry \
          ros-jazzy-compressed-image-transport \
          ros-jazzy-compressed-depth-image-transport \
          ros-jazzy-theora-image-transport \
          ros-jazzy-nav2-behavior-tree \
          ros-jazzy-nav2-bt-navigator \
          ros-jazzy-tf-transformations \
          ros-jazzy-nav2-bringup \
          ros-jazzy-navigation2 \
          ros-jazzy-opennav-docking \
          fields2cover \
          tf_transformations \
          interactive_markers \
          topological_navigation \
          topological_navigation_msgs \
          topological_navigation_visual \
          topological_nav_simulator \
          mongodb_store \
          strands_navigation_msgs \
          nicegui \
          python3-pymavlink-pip \
          septentrio_gnss_driver \
          ublox_dgnss \
          rtcm_msgs \
          transforms3d \
          pyserial \
          usb_cam \
          image_transport \
          foxglove_bridge \
          lizard \
          ament_python \
          gazebo_ros \
          devkit_simulation \
          caatinga_nav \
          caatinga_vision \
          sowbot_row_follow \
          yolox \
          tmux \
          pipx \
          sentor" && \
      break || (echo "rosdep attempt $i failed, retrying in 15s..." && sleep 15); \
    done && \
    rm -rf /var/lib/apt/lists/*

ARG CACHEBUST=1  ## Move this line earlier in the file if you want to start the build process earlier

# ============================================================
# Stage 10: colcon Build (throttled + split into cached layers)
# ============================================================
# The build is limited to avoid exhausting RAM on small boards (e.g. 4 GB):
#   - BUILD_JOBS caps compiler processes per package (make -jN).
#   - --executor sequential builds one package at a time.
# Peak memory is roughly BUILD_JOBS x ~1 GB. Raise BUILD_JOBS only if btop shows
# memory staying under ~3 GiB, e.g.  --build-arg BUILD_JOBS=3
#
# cv_bridge / image_geometry come from src/vision_opencv and are built here,
# AFTER numpy 2 is in place, so the boost extension links against numpy 2's
# headers. Any apt-prebuilt cv_bridge is removed first so its numpy-1.x .so
# cannot shadow the source build on the ament prefix.
ARG BUILD_JOBS=2

# 10.0 apt packages + removal of the stale apt cv_bridge files
RUN apt-get update && \
    apt-get install -f -y && \
    for i in 1 2 3 4 5; do \
      apt-get install -y --no-install-recommends \
        ros-jazzy-web-video-server \
        xvfb \
        x11-utils \
        x11vnc \
        websockify \
        novnc \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-rtcm-msgs \
        ros-jazzy-ntrip-client \
        ros-jazzy-nmea-msgs \
        ros-jazzy-libcurl-vendor \
        ros-jazzy-interactive-markers \
        ros-jazzy-tf-transformations \
        ros-jazzy-rviz2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-navigation2 \
        ros-jazzy-topic-tools \
        usbutils libusb-1.0-0-dev && \
      break || { [ "$i" -lt 5 ] || exit 1; \
        echo "Stage 10 apt attempt $i failed, retrying in 15s..."; sleep 15; }; \
    done && \
    # Remove only the cv_bridge/image_geometry FILES (numpy-1.x .so + python),
    # NOT the apt packages — `apt-get remove ros-jazzy-cv-bridge` cascades into
    # usb_cam, navigation2, nav2-bringup and the image-transport plugins, which
    # then never come back. The source build in /workspace/install overlays the
    # base on AMENT_PREFIX_PATH anyway; we just delete the stale numpy-1.x .so
    # and python module from the base prefix so they can't be imported first.
    rm -rf /opt/ros/jazzy/lib/python3.12/site-packages/cv_bridge \
           /opt/ros/jazzy/lib/python3.12/site-packages/image_geometry \
           /opt/ros/jazzy/lib/python3.12/site-packages/cv_bridge-*.dist-info \
           /opt/ros/jazzy/lib/libcv_bridge.so \
           /opt/ros/jazzy/lib/libimage_geometry.so 2>/dev/null || true && \
    pip install --break-system-packages --no-cache-dir transforms3d && \
    apt-get clean && rm -rf /var/lib/apt/lists/*

# 10.1 cv_bridge + image_geometry (vision_opencv) — heavy, cached on its own
RUN . /opt/ros/jazzy/setup.sh && \
    MAKEFLAGS="-j${BUILD_JOBS}" CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}" \
    colcon build --symlink-install \
      --executor sequential \
      --packages-up-to cv_bridge image_geometry \
      --cmake-args -DCMAKE_BUILD_TYPE=Release

# 10.2 ublox_dgnss + fusioncore — heavy C++ (Eigen/Boost), cached on its own.
#      Selected by path so this works without knowing their exact package names.
RUN . /opt/ros/jazzy/setup.sh && \
    . /workspace/install/setup.sh && \
    MAKEFLAGS="-j${BUILD_JOBS}" CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}" \
    colcon build --symlink-install \
      --executor sequential \
      --paths src/ublox_dgnss src/fusioncore \
      --cmake-args -DCMAKE_BUILD_TYPE=Release

# 10.3 Everything else. Already-built packages are re-checked by colcon but
#      their make step is a near no-op, so this only compiles what remains.
RUN . /opt/ros/jazzy/setup.sh && \
    . /workspace/install/setup.sh && \
    MAKEFLAGS="-j${BUILD_JOBS}" CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}" \
    colcon build --symlink-install \
      --executor sequential \
      --cmake-args -DCMAKE_BUILD_TYPE=Release

# Smoke-test: cv_bridge must import cleanly under numpy 2 (the crop_row_node fix)
RUN . /opt/ros/jazzy/setup.sh && \
    . /workspace/install/setup.sh && \
    python3 -c "import numpy; from cv_bridge import CvBridge; CvBridge(); print('cv_bridge OK on numpy', numpy.__version__)"

# ============================================================
# Stage 10.5: pipx + tmule
# ============================================================
# pipx was never actually installed anywhere upstream — only referenced in
# the Stage 9 rosdep --skip-keys list, which just tells rosdep to ignore it,
# not install it. Install it explicitly here before using it.
RUN apt-get update && \
    apt-get install -y --no-install-recommends pipx && \
    apt-get clean && rm -rf /var/lib/apt/lists/* && \
    pipx install tmule && \
    pipx ensurepath

# pipx installs binaries to ~/.local/bin by default. `pipx ensurepath` only
# patches ~/.bashrc / shell profiles for *interactive* shells — it has no
# effect on the non-interactive `bash -c ... exec "$@"` in ENTRYPOINT below.
# Set PATH explicitly so `tmule` is actually reachable at runtime.
ENV PATH="/root/.local/bin:${PATH}"

ARG INSTALL_SIM=false
RUN if [ "$INSTALL_SIM" = "true" ]; then \
      apt-get update && apt-get install -y \
        gz-harmonic ros-jazzy-ros-gz-sim && \
      rm -rf /var/lib/apt/lists/*; \
    fi
# NOTE: both hardware/neo and sim images now run NumPy 2.x. gz-harmonic also
# requires numpy>=2, so the previous per-image numpy split is gone — the only
# difference INSTALL_SIM makes is adding gz-harmonic + ros-gz-sim.

# ============================================================
# Stage 11: Runtime Environment
# ============================================================
# RMW set after build — setting before colcon can disrupt DDS discovery
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ENTRYPOINT ["/bin/bash", "-c", \
  "source /opt/ros/jazzy/setup.bash && \
  [ -f /workspace/install/setup.bash ] && source /workspace/install/setup.bash && \
  exec \"$@\"", "--"]
CMD ["bash"]
