#!/usr/bin/env bash
# Drive the spawned rover_ackermann_livo in a slow circle by publishing
# wheel-velocity actuator commands + a steady steering angle. Replaces the
# PX4 offboard/manual path we had to drop. Kill with Ctrl-C.
#
# The joint plugins in the rover SDF subscribe to these topics:
#   <model>/command/motor_speed     gz.msgs.Actuators   (all 4 wheels)
#   <model>/servo_0                  gz.msgs.Double     (front steering angle)
set -euo pipefail

: "${MODEL_NAME:=rover_ackermann_livo}"
: "${WHEEL_SPEED:=8.0}"    # rad/s per wheel
: "${STEER_ANGLE:=0.25}"   # radians

MOTOR_TOPIC="/model/${MODEL_NAME}/command/motor_speed"
SERVO_TOPIC="/model/${MODEL_NAME}/servo_0"

echo "[drive] publishing wheel=$WHEEL_SPEED rad/s, steer=$STEER_ANGLE rad"
echo "[drive]   motor: $MOTOR_TOPIC"
echo "[drive]   servo: $SERVO_TOPIC"

# Publish steering angle once (position controller holds it).
gz topic -t "$SERVO_TOPIC" -m gz.msgs.Double -p "data: $STEER_ANGLE"

# Publish wheel velocities at 20 Hz in a loop.
while true; do
  gz topic -t "$MOTOR_TOPIC" -m gz.msgs.Actuators \
    -p "velocity: [$WHEEL_SPEED, $WHEEL_SPEED, $WHEEL_SPEED, $WHEEL_SPEED]" \
    > /dev/null 2>&1 || true
  sleep 0.05
done
