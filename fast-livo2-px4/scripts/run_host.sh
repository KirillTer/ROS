#!/usr/bin/env bash
# Host-side launcher (macOS). Starts the PX4 SITL + gz-sim world with our
# forked rover model, then the gz->TCP bridge. Meant to be run from any cwd.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
FL2="$REPO_ROOT/fast-livo2-px4"
PX4_DIR="$REPO_ROOT/PX4-Autopilot"
GZ_WS="$REPO_ROOT/workspace"

# --- Gazebo environment ------------------------------------------------------
# Pull gz-sim binaries + libraries from the user's workspace build.
# shellcheck disable=SC1091
source "$GZ_WS/install/setup.bash"
# setup.bash doesn't always export DYLD_LIBRARY_PATH on macOS; pin it.
export DYLD_LIBRARY_PATH="$GZ_WS/install/lib:${DYLD_LIBRARY_PATH:-}"

# Make our custom model + world discoverable by gz-sim and PX4.
export GZ_SIM_RESOURCE_PATH="$FL2/models:$FL2/worlds:${GZ_SIM_RESOURCE_PATH:-}"

# --- PX4 overrides -----------------------------------------------------------
# The rover_ackermann airframe (51000) reads these vars for defaults.
export PX4_GZ_WORLD="rover_livo"
export PX4_SIM_MODEL="rover_ackermann_livo"

# --- Start the bridge in background ------------------------------------------
BRIDGE="$FL2/bridge/build/gz_tcp_relay"
if [ ! -x "$BRIDGE" ]; then
  echo "[run_host] building bridge..." >&2
  cmake -S "$FL2/bridge" -B "$FL2/bridge/build" >/dev/null
  cmake --build "$FL2/bridge/build" -j >/dev/null
fi

"$BRIDGE" &
BRIDGE_PID=$!
trap 'kill $BRIDGE_PID 2>/dev/null || true' EXIT

echo "[run_host] bridge PID=$BRIDGE_PID listening on :7400"
echo "[run_host] starting PX4 + gz-sim (model=$PX4_SIM_MODEL world=$PX4_GZ_WORLD)"

cd "$PX4_DIR"
make px4_sitl gz_rover_ackermann
