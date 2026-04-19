#!/usr/bin/env bash
# Convenience wrapper around docker compose. Builds on first run, then
# launches fastlivo roslaunch inside the container.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COMPOSE_DIR="$SCRIPT_DIR/../docker"

cd "$COMPOSE_DIR"
docker compose build
docker compose run --rm fastlivo \
  roslaunch fastlivo_rover_bringup rover_livo.launch rviz:=false
