#!/usr/bin/env bash
# Start gz-sim with the rover_livo world, spawn the rover_ackermann_livo
# model into it, and publish sensors. Headless by default (software OpenGL
# is slow in Docker-on-Mac; the GUI is rarely worth it).
#
# This script stands in for `make px4_sitl gz_rover_ackermann` because PX4
# main needs Gazebo Harmonic (gz-transport13+), which is not available on
# Ubuntu 20.04 / ROS Noetic. See README for the incompatibility analysis.
set -euo pipefail

: "${GZ_SIM_HEADLESS:=1}"

# Models live in the bind-mounted fork + PX4 main tree's models dir. The
# compose file overlays both into the canonical PX4 model path so the
# mesh URI `model://rover_ackermann/meshes/...` resolves.
export GZ_SIM_RESOURCE_PATH="\
/root/PX4-Autopilot/Tools/simulation/gz/models:\
/root/PX4-Autopilot/Tools/simulation/gz/worlds:\
/host_px4_models:\
${GZ_SIM_RESOURCE_PATH:-}"

# Spawn-from-world: our rover_livo.sdf does not <include> the rover, so
# we spawn the model via gz service call after the server comes up.
WORLD_FILE=/root/PX4-Autopilot/Tools/simulation/gz/worlds/rover_livo.sdf

echo "[start_sim] launching gz-sim server (headless=$GZ_SIM_HEADLESS)"
if [ "$GZ_SIM_HEADLESS" = "1" ]; then
  gz sim -s -r "$WORLD_FILE" &
else
  gz sim -r "$WORLD_FILE" &
fi
GZ_PID=$!
trap 'kill $GZ_PID 2>/dev/null || true' EXIT

echo "[start_sim] waiting for gz server..."
for i in $(seq 1 30); do
  if gz topic -l 2>/dev/null | grep -q "/world/rover_livo"; then
    echo "[start_sim] gz server up"
    break
  fi
  sleep 1
done

echo "[start_sim] spawning rover_ackermann_livo at (0, 0, 0.2)"
gz service -s /world/rover_livo/create \
  --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
  --timeout 5000 \
  --req 'sdf_filename: "rover_ackermann_livo" name: "rover_ackermann_livo" pose: { position: { x: 0 y: 0 z: 0.2 } }'

echo "[start_sim] rover spawned; keeping gz in foreground"
wait $GZ_PID
