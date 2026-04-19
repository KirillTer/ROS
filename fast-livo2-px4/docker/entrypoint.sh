#!/usr/bin/env bash
# Build the catkin workspace if devel/ is missing or REBUILD=1, then hand off.
set -e
source /opt/ros/noetic/setup.bash
cd /ws

if [ "${REBUILD:-0}" = "1" ] || [ ! -f /ws/devel/setup.bash ]; then
  echo "[entrypoint] catkin_make (Release)..."
  catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"
fi

source /ws/devel/setup.bash
exec "$@"
