#!/usr/bin/env bash
# Start the ROS1 side: gz_ros1_bridge + FAST-LIVO2 laserMapping.
# Assumes PX4 + gz-sim are already running (see start_sim.sh).
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
exec roslaunch fastlivo_rover_bringup rover_livo.launch rviz:=false "$@"
