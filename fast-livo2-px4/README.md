# FAST-LIVO2 on PX4 + gz-sim rover (single-container build)

This integration runs the upstream ROS1 [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)
against a PX4 Ackermann rover simulated in Gazebo Garden — **all inside one
Linux arm64 Docker container** on an Apple Silicon Mac.

## Why single-container

Two Mac-specific issues ruled out a split setup:

1. **gz-sim crashes on macOS at physics step with the rover model**
   (ODE AABB assertion, reproduces with the stock PX4 `rover_ackermann`
   too — not caused by our fork). The crash goes away on Linux.
2. **gz-transport's UDP multicast discovery does not reliably cross the
   Docker Desktop VM boundary on macOS.** Keeping gz-sim on the host and
   FAST-LIVO2 in Docker required a custom TCP bridge. Putting everything
   in one container means gz-transport runs on loopback and we talk to
   it directly from a ROS1 node via `gz::transport::Node::Subscribe`.

## Architecture

```
┌── Docker container (linux/arm64) ───────────────────────────────────┐
│                                                                      │
│   [PX4 SITL] ── [gz-sim Garden] ──┐                                 │
│                  rover_livo world  │  gz-transport12 (loopback)     │
│                  rover_ackermann_  ▼                                 │
│                  livo model     [gz_ros1_bridge_node]               │
│                                    │  ROS1 topics                   │
│                                    ▼                                 │
│                               /rover/imu                             │
│                               /rover/lidar_points                    │
│                               /rover/camera/image_raw                │
│                                    │                                 │
│                                    ▼                                 │
│                          [fastlivo_mapping]                          │
│                          (FAST-LIVO2 laserMapping)                   │
│                                    │                                 │
│                                    ▼                                 │
│                       odometry + dense map                           │
└──────────────────────────────────────────────────────────────────────┘
```

## Layout

```
fast-livo2-px4/
├── models/rover_ackermann_livo/    Fork of PX4 rover_ackermann with a
│                                    16-beam gpu_lidar + 640x480 camera
│                                    on base_link.
├── worlds/rover_livo.sdf           World + sensors-system plugin + a
│                                    few coloured walls/pillars for
│                                    visual/LiDAR features.
├── docker/                          Dockerfile, entrypoint, compose.
├── ros1_ws/
│   ├── gz_ros1_bridge/             gz-transport → ROS1 bridge (one node).
│   └── fastlivo_rover_bringup/     launch + YAML config + start scripts.
├── bridge/                          LEGACY host-side TCP relay (unused).
└── scripts/                         LEGACY host orchestration (unused).
```

## Prereqs

- Apple Silicon Mac, macOS 13+
- Docker Desktop 4.30+ (with arm64 + multi-platform)
- ≥16 GB free disk (image ~12 GB)

## Build

```bash
cd fast-livo2-px4/docker
docker compose build        # 15–25 min first time (PX4 build + ROS deps)
```

## Run

Three steps, in three terminals (or `docker compose exec` twice into the
same container):

```bash
# Terminal 1 — start the stack in the background:
cd fast-livo2-px4/docker
docker compose up -d

# Terminal 2 — start PX4 SITL + gz-sim (headless):
docker compose exec fastlivo /ws/src/fastlivo_rover_bringup/scripts/start_sim.sh

# Terminal 3 — once you see `Ready for takeoff!` from PX4, start FAST-LIVO2:
docker compose exec fastlivo /ws/src/fastlivo_rover_bringup/scripts/start_fastlivo.sh
```

First invocation triggers a catkin_make of the overlay packages (gz_ros1_bridge,
fastlivo_rover_bringup) plus the baked-in FAST-LIVO2 + rpg_vikit. Subsequent
runs skip rebuilding unless `REBUILD=1 docker compose up -d` is set.

## Visualisation

rviz over X on macOS is brittle; two easier paths:

1. **Foxglove Studio** (recommended). In any container shell:
   ```
   apt install -y ros-noetic-foxglove-bridge
   rosrun foxglove_bridge foxglove_bridge
   ```
   Then on the Mac, open Foxglove and connect to `ws://localhost:8765`
   (the compose file already publishes that port).

2. **rviz inside the container via XQuartz**. Install XQuartz on Mac,
   `xhost +localhost`, and add to the compose service:
   `DISPLAY=host.docker.internal:0`, a volume for `/tmp/.X11-unix`.
   Expect sluggish software-rendered output.

## Driving the rover

PX4 exposes MAVLink on UDP 14550 (the compose file forwards it from the
container). Connect QGroundControl on the Mac and drive/arm/offboard.

For a bare-bones headless smoke-drive without QGC:

```bash
docker compose exec fastlivo bash -lc '
  source /opt/ros/noetic/setup.bash
  # Wait for PX4 to come up then command a small drive step via the PX4 shell:
  echo "commander arm; commander mode auto:mission" | nc -u -w1 localhost 14550
'
```

(PX4 rovers use rover-specific commands — see PX4 docs for the full flow.)

## What to verify

After both `start_sim.sh` and `start_fastlivo.sh` are running:

```bash
docker compose exec fastlivo bash -lc '
  source /ws/devel/setup.bash
  gz topic -l | grep rover_ackermann_livo        # gz side
  rostopic list | grep /rover                    # bridge side
  rostopic hz /rover/lidar_points                # expect ~10 Hz
  rostopic hz /rover/imu                         # expect ~250 Hz
'
```

FAST-LIVO2 prints `publish_odometry` at ~10 Hz once the rover is moving.

## Known tuning knobs

- **Camera/LiDAR extrinsic**: `ros1_ws/fastlivo_rover_bringup/config/rover_livo.yaml`
  ships with identity rotation. If FAST-LIVO2 rejects visual features,
  the likely fix is the optical-frame convention (+Z forward, +X right,
  +Y down) on `Rcl`.
- **IMU noise**: the SDF models a noise-quiet IIM42653. If LIO diverges,
  bump `imu.acc_cov` / `gyr_cov`.
- **blind**: raise if the LiDAR hits parts of the rover itself.
