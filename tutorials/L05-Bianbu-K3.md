# L05 — Bianbu / SpacemiT K3 (RVA23)

This note covers running ROS 2 on a **SpacemiT K3** board (8x X60 + 8x A100,
RVA23, riscv64) with **Bianbu** (Ubuntu-derived). It complements L01–L04: on
Bianbu the simplest path is usually **native apt packages**, not a Docker
source build.

## 0. What you need

- K3 board (e.g. K3 Pico-ITX) running **Bianbu ≥ 4.0.1**, `uname -m` = `riscv64`
- Network access to the configured Bianbu apt repositories
- For distributed tests: an x86/arm64 host on the same LAN (for RViz/Gazebo)

> Status: this guide and `script/bianbu/dockerfile.base` were drafted from the
> Bianbu packaging setup and the RuyiSDK K3 ROS 2 course. Hardware validation
> on a K3 board is pending — please report corrections/versions in issue #1.

## 1. Native path (recommended on K3)

Bianbu ships ROS 2 Humble packages in its apt repositories:

```bash
source /etc/os-release
test "$ID" = bianbu && echo "Bianbu $VERSION_ID"
uname -m   # riscv64

sudo apt-get update
sudo apt-get install -y \
  ros-humble-ros-base \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosbag2 \
  ros-humble-tf2-tools \
  ros-humble-demo-nodes-cpp ros-humble-demo-nodes-py \
  python3-colcon-common-extensions python3-rosdep
```

If your image does not have `ros-humble-ros-base` in apt, check that the
Bianbu repositories for your image are configured (SpacemiT ships them with
Bianbu 4.x) — see the output of `apt-cache policy ros-humble-ros-base`.

Environment:

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
```

Smoke test:

```bash
# terminal A
ros2 run demo_nodes_cpp talker
# terminal B
ros2 run demo_nodes_py listener
```

Optional extras for SLAM work (all from the same apt repos):

```bash
sudo apt-get install -y \
  ros-humble-slam-toolbox ros-humble-nav2-bringup \
  ros-humble-robot-state-publisher ros-humble-tf-transformations \
  ros-humble-rtabmap-ros ros-humble-usb-cam
```

For K3 cross-machine DDS tests, keep the **same** `RMW_IMPLEMENTATION`,
`ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY=0` on both ends, and `unset
CYCLONEDDS_URI`. Verify `ros2 node list` / `ros2 topic list` see the other host.

### SLAM on K3

- For Lightweight 2D LiDAR SLAM (Gmapping) and LIO-SAM, build from source in
  `~/ros2_ws/src` with `colcon build --merge-install` (see L03; the same
  packages build against the apt ROS 2 Humble install).
- For ORB-SLAM3 visual SLAM, expect to tune down resolution/fps on K3 (see the
  hardware notes in L03/L04); the reference board there is an 8-core TH1520.

## 2. Container / build-farm path

Use this when you want a reproducible image or need x86-side cross-builds:

```bash
# supply a Bianbu riscv64 userspace image/rootfs image
docker buildx build --platform linux/riscv64 \
  --build-arg BIANBU_BASE_IMAGE=<bianbu-riscv64-image> \
  -f script/bianbu/dockerfile.base -t ros2_riscv_bianbu:humble --load .
```

The Dockerfile installs `ros-humble-ros-base` + CycloneDDS + colcon from the
Bianbu/Ubuntu apt repos. If you only need the prebuilt ROS 2 base from this
repo, the existing `script/ubuntu/dockerfile.jazzy.base` route in L01/L02 still
works (build under QEMU, export to the board), but it builds ROS from source
and is much slower than native Bianbu packages.

## 3. Target table row (for README)

| Target | Board / OS | ROS 2 | Path |
|---|---|---|---|
| `script/bianbu/` | SpacemiT K3 / Bianbu ≥ 4.0.1 (riscv64) | Humble (apt) | native packages; Dockerfile provided for image builds |

## 4. Known pitfalls

- **Python version**: keep the board Python version consistent with any
  colcon-built packages (`python3 --version`); mismatches cause import errors
  at runtime.
- **DDS domain**: `ROS_DOMAIN_ID` must match across machines; never leave a
  host-side (x86) ROS 2 Jazzy daemon on the same domain as a K3 Humble node
  during tests — it can cause discovery/deserialization issues.
- **Bianbu version**: `ros-humble-*` package availability/versions track the
  Bianbu release; upgrade Bianbu (`apt full-upgrade`) first if a package is
  missing.
- **Power/thermal**: K3 peak load during SLAM + colcon builds; use a adequate
  5V/3A supply and heatsink.

## 5. References

- SpacemiT Bianbu ROS 2 docs: https://github.com/spacemit-com/docs-ros
- RuyiSDK ROS 2 K3 course: https://github.com/DuoQilai/ROS2_RISCV
- Tracking issue: https://github.com/RLC-Lab/riscv-ros2/issues/1
