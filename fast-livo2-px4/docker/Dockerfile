# FAST-LIVO2 + PX4 SITL + Gazebo Garden, all in one arm64-native image.
#
# One container runs the whole stack (PX4 SITL + gz-sim + FAST-LIVO2) because
# Gazebo on macOS crashes in ODE at physics-step on rover spawn, and because
# gz-transport's UDP multicast discovery does not reliably cross the Docker
# Desktop VM boundary. Inside Linux+Docker, gz-transport works on loopback
# and ODE behaves normally.
#
# Baked into the image:
#   - ROS1 Noetic
#   - Gazebo Garden (gz-sim 7)
#   - upstream hku-mars/FAST-LIVO2 + xuankuzcr/rpg_vikit
#   - patched Sophus a621ff
#   - PX4-Autopilot (release/1.15), prebuilt for SITL
#
# Bind-mounted at runtime (for fast iteration):
#   /ws/src/gz_ros1_bridge, /ws/src/fastlivo_rover_bringup
#   /root/PX4-Autopilot/Tools/simulation/gz/models/rover_ackermann_livo
#   /root/PX4-Autopilot/Tools/simulation/gz/worlds/rover_livo.sdf

FROM ros:noetic-ros-base-focal

ARG DEBIAN_FRONTEND=noninteractive

# --- OSRF apt repo for gz-msgs9 (matches the host Gazebo Garden protos). -----
RUN apt-get update && apt-get install -y --no-install-recommends \
      curl gnupg lsb-release ca-certificates \
    && curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
       -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
       > /etc/apt/sources.list.d/gazebo-stable.list \
    && rm -rf /var/lib/apt/lists/*

# --- System + ROS1 build deps + Gazebo Garden + PX4 build deps --------------
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git sudo \
      libeigen3-dev libpcl-dev libopencv-dev libboost-all-dev \
      libgoogle-glog-dev libfmt-dev \
      libgz-transport12-dev libgz-msgs9-dev libprotobuf-dev protobuf-compiler \
      gz-garden \
      python3-catkin-tools python3-rosdep python3-pip python3-numpy \
      ros-noetic-rviz ros-noetic-cv-bridge ros-noetic-image-transport \
      ros-noetic-pcl-conversions ros-noetic-pcl-ros \
      ros-noetic-eigen-conversions \
      ros-noetic-tf ros-noetic-tf2-ros \
      ros-noetic-sensor-msgs ros-noetic-nav-msgs ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# --- Sophus (pinned to FAST-LIVO2 README's a621ff, patched) ------------------
# FAST-LIVO2 and rpg_vikit #include <sophus/se3.h> (non-templated). Only the
# a621ff-era Sophus ships that layout; post-2020 Sophus uses templated
# se3.hpp with a different API. We take a621ff and patch two issues that
# prevent it from building / being discovered on modern toolchains:
#   1. `unit_complex_.imag() = 0.;` — C++17 disallows assigning to the
#      rvalue returned by std::complex<>::imag(); use the C++11 setter.
#   2. No CMake config file is installed — write a minimal SophusConfig.cmake
#      so downstream `find_package(Sophus)` succeeds.
RUN git clone https://github.com/strasdat/Sophus.git /tmp/Sophus \
    && cd /tmp/Sophus && git checkout a621ff \
    && sed -i 's/unit_complex_\.real() = \([^;]*\);/unit_complex_.real(\1);/g' sophus/so2.cpp \
    && sed -i 's/unit_complex_\.imag() = \([^;]*\);/unit_complex_.imag(\1);/g' sophus/so2.cpp \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j"$(nproc)" \
    && mkdir -p /usr/local/include/sophus /usr/local/lib/cmake/Sophus \
    && cp sophus/*.h  /usr/local/include/sophus/ \
    && cp build/libSophus.so /usr/local/lib/ \
    && printf '%s\n' \
        'set(Sophus_INCLUDE_DIRS /usr/local/include)' \
        'set(Sophus_LIBRARIES /usr/local/lib/libSophus.so)' \
        'set(Sophus_FOUND TRUE)' \
        'if(NOT TARGET Sophus::Sophus)' \
        '  add_library(Sophus::Sophus UNKNOWN IMPORTED)' \
        '  set_target_properties(Sophus::Sophus PROPERTIES' \
        '    IMPORTED_LOCATION /usr/local/lib/libSophus.so' \
        '    INTERFACE_INCLUDE_DIRECTORIES /usr/local/include)' \
        'endif()' \
      > /usr/local/lib/cmake/Sophus/SophusConfig.cmake \
    && rm -rf /tmp/Sophus \
    && ldconfig

# --- Catkin workspace, populated with upstream FAST-LIVO2 + rpg_vikit --------
RUN mkdir -p /ws/src
WORKDIR /ws/src
RUN git clone https://github.com/hku-mars/FAST-LIVO2.git \
 && git clone https://github.com/xuankuzcr/rpg_vikit.git

# Note: PX4 was originally part of this image, but it cannot be reconciled
# with our ROS1 Noetic stack: PX4 main requires Gazebo Harmonic
# (gz-transport13+), Harmonic is not packaged for Ubuntu 20.04, and ROS1
# Noetic is only supported on 20.04. PX4 main also added the rover_ackermann
# model after Garden support was dropped, so there is no PX4 commit that has
# both. We drive the rover directly via gz-sim topic commands instead.

WORKDIR /ws

RUN echo 'source /opt/ros/noetic/setup.bash'              >> /root/.bashrc \
 && echo '[ -f /ws/devel/setup.bash ] && source /ws/devel/setup.bash' >> /root/.bashrc

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
