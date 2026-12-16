<div align="center">

<img src="docs/assets/hero.svg" alt="ros2-basalt" width="100%">

[![Build](https://github.com/caiomauro/ros2-basalt/actions/workflows/build.yml/badge.svg)](https://github.com/caiomauro/ros2-basalt/actions/workflows/build.yml)
[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-white?logo=ros&logoColor=black)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-white?logo=cplusplus&logoColor=black)](https://isocpp.org/)
[![BSD 3--Clause](https://img.shields.io/badge/license-BSD_3--Clause-white)](LICENSE)

**Camera and IMU topics in. ROS 2 odometry out.**

A general-purpose ROS 2 interface for
[Basalt](https://github.com/VladyslavUsenko/basalt) visual-inertial odometry.

</div>

## What it does

`ros2-basalt` connects ordinary ROS 2 sensors to Basalt without tying the
estimator to a particular robot, flight controller, camera vendor, or
simulator.

- Mono or synchronized stereo input
- Standard `sensor_msgs/msg/Image` and `sensor_msgs/msg/Imu` interfaces
- Live-topic and deterministic rosbag2 modes
- Pose, odometry, path, tracking, and health outputs
- Bounded queues and ordered camera/IMU delivery
- Optional debug visuals and accepted-input recording

Use it on a drone, rover, handheld rig, simulator, or dataset player. Vehicle
control and global navigation belong in downstream packages.

## Quick start

Supported baseline: Ubuntu 22.04 and ROS 2 Humble.

```bash
export https_proxy=http://127.0.0.1:10808
export http_proxy=http://127.0.0.1:10808
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/caiomauro/ros2-basalt.git basalt_wrapper

source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

cd src/basalt_wrapper
./scripts/setup_basalt.sh

cd ~/ros2_ws
 colcon build --packages-select basalt_wrapper --cmake-clean-cache --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=Yes
source install/setup.bash
```

Launch it with your calibration and estimator configuration:

```bash
ros2 launch basalt_wrapper basalt_node.launch.py \
  left_image_topic:=/stereo/left/image_raw \
  right_image_topic:=/stereo/right/image_raw \
  imu_topic:=/imu/data \
  calib_path:=/absolute/path/to/calibration.json \
  config_path:=/absolute/path/to/vio_config.json

FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubt/workspace/basalt_ws/ros2-basalt/basalt_overlay_shm.xml \
ros2 launch basalt_wrapper basalt_node.launch.py \
  left_image_topic:=/sensor/camera/stereo_left/image/raw \
  right_image_topic:=/sensor/camera/stereo_right/image/raw \
  imu_topic:=/sensor/imu/orin \
  path_publish_stride:=1 \
  use_imu:=true \
  debug_visual_rate_hz:=100.0 \
  calib_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/example_stereo_calib.json \
  config_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/example_vio_config.json

ros2 launch basalt_wrapper basalt_node.launch.py \
  left_image_topic:=/sensor/camera/head_stereo_left/color/raw \
  right_image_topic:=/sensor/camera/head_stereo_right/color/raw \
  imu_topic:=/mc/imu_states/head_imu \
  calib_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/vslam_stereo_calib.json \
  config_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/example_vio_config.json
```

That is the complete core setup. The two camera messages must have matching
exposure timestamps, and all cameras and the IMU must share one clock domain.

## ROS interface

### Inputs

| Launch argument     | Default             | Purpose                                 |
| ------------------- | ------------------- | --------------------------------------- |
| `left_image_topic`  | `/camera/image_raw` | Mono or left camera image               |
| `right_image_topic` | empty               | Right image for stereo rigs             |
| `imu_topic`         | `/imu/data`         | Calibrated IMU samples                  |
| `calib_path`        | empty               | Basalt camera/IMU calibration JSON      |
| `config_path`       | empty               | Basalt estimator configuration JSON     |
| `input_mode`        | `ros_topics`        | `ros_topics` or `rosbag2`               |
| `bag_uri`           | empty               | Bag directory when using `rosbag2` mode |

### Outputs

| Topic or service             | Type                            |
| ---------------------------- | ------------------------------- |
| `/basalt/odometry`           | `nav_msgs/msg/Odometry`         |
| `/basalt/pose`               | `geometry_msgs/msg/PoseStamped` |
| `/basalt/path`               | `nav_msgs/msg/Path`             |
| `/basalt/pose_cloud`         | `sensor_msgs/msg/PointCloud`    |
| `/basalt/tracking_overlay`   | `sensor_msgs/msg/Image`         |
| `/basalt/tracked_points`     | `sensor_msgs/msg/PointCloud`    |
| `/basalt/get_debug_snapshot` | `std_srvs/srv/Trigger`          |

Debug image and feature topics are enabled with
`publish_debug_visuals:=true`. Every topic can be remapped with normal ROS 2
remapping rules.

The odometry pose is expressed in `path_frame_id`. Its linear and angular
twist are expressed in `body_frame_id`, matching the `nav_msgs/msg/Odometry`
parent/child frame contract.

With `use_imu:=true`, `/basalt/pose` publishes at accepted IMU timestamps
after the first VIO state is available. It predicts the IMU/body pose in
`path_frame_id` and incorporates each new visual correction into subsequent
predictions without republishing old timestamps. `publish_rate_hz` does not
throttle this stream. Odometry, path, and pose cloud still use visual states.
With `use_imu:=false`, `/basalt/pose` is published with visual odometry as before.

## Offline bags

For repeatable evaluation, let the node read rosbag2 directly:

```bash
ros2 launch basalt_wrapper basalt_node.launch.py \
  input_mode:=rosbag2 \
  bag_uri:=/data/sequence \
  left_image_topic:=/cam0/image_raw \
  right_image_topic:=/cam1/image_raw \
  imu_topic:=/imu0 \
  calib_path:=/data/calibration.json \
  config_path:=/data/vio_config.json

  ros2 launch basalt_wrapper basalt_node.launch.py \
  input_mode:=rosbag2 \
  bag_uri:=/home/ubt/workspace/datasets/shenzhen-car-1_bgr8 \
  left_image_topic:=/sensor/camera/head_stereo_left/color/raw \
  right_image_topic:=/sensor/camera/head_stereo_right/color/raw \
  imu_topic:=/mc/imu_states/head_imu \
  calib_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/vslam_stereo_calib.json \
  config_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/example_vio_config.json
  # 纯双目
  ros2 launch basalt_wrapper basalt_node.launch.py \
  input_mode:=rosbag2 \
  bag_uri:=/home/ubt/workspace/datasets/shenzhen-car-1_bgr8 \
  left_image_topic:=/sensor/camera/head_stereo_left/color/raw \
  right_image_topic:=/sensor/camera/head_stereo_right/color/raw \
  use_imu:=false \
  bag_reorder_window_ns:=100000000 \
  calib_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/vslam_stereo_calib.json \
  config_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/example_vio_config.json
  # 双目+IMU
  ros2 launch basalt_wrapper basalt_node.launch.py \
  input_mode:=rosbag2 \
  bag_uri:=/home/ubt/workspace/datasets/shenzhen-car-1_bgr8 \
  left_image_topic:=/sensor/camera/head_stereo_left/color/raw \
  right_image_topic:=/sensor/camera/head_stereo_right/color/raw \
  imu_topic:=/mc/imu_states/head_imu \
  use_imu:=true \
  imu_startup_calibration_enabled:=true \
  bag_reorder_window_ns:=100000000 \
  calib_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/vslam_stereo_calib.json \
  config_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/example_vio_config.json

  ros2 launch basalt_wrapper basalt_node.launch.py \
  input_mode:=rosbag2 \
  bag_uri:=/home/ubt/workspace/datasets/beijing5f_all_2_bgr8 \
  left_image_topic:=/sensor/camera/head_stereo_left/color/raw \
  right_image_topic:=/sensor/camera/head_stereo_right/color/raw \
  imu_topic:=/mc/imu_states/head_imu \
  use_imu:=true \
  imu_startup_calibration_enabled:=false \
  bag_reorder_window_ns:=100000000 \
  calib_path:=/home/ubt/workspace/datasets/beijing5f_all_2_bgr8/vslam_stereo_calib.json \
  config_path:=/home/ubt/workspace/basalt_ws/ros2-basalt/config/example_vio_config.json
```

Direct bag mode orders measurements by sensor timestamp and avoids DDS playback
jitter. Live mode can optionally save the exact inputs accepted by the wrapper
with `accepted_input_bag_path`.

## Configure a sensor rig

A real calibration must describe the actual camera intrinsics, stereo
extrinsics, IMU-to-camera transform, clock offset, IMU rate, noise density, and
bias random walk. The two files in [`config/`](config/) are generic smoke-test
fixtures only. See the [configuration notes](config/README.md) before adapting
them.

Useful runtime controls include:

- `max_pending_imu_inputs` and `max_pending_image_inputs` for queue bounds;
- `imu_startup_calibration_enabled` for an optional stationary startup check;
- `health_max_*` and `health_*_consecutive_states` for estimator monitoring;
- `max_stereo_input_rate_hz` for compute-limited platforms; and
- `path_frame_id` and `body_frame_id` for the published frame contract.

List every available setting with:

```bash
ros2 launch basalt_wrapper basalt_node.launch.py --show-args
```

## Build options

| CMake option                           |  Default | Purpose                                 |
| -------------------------------------- | -------: | --------------------------------------- |
| `BASALT_WRAPPER_BUNDLE_BASALT_LIBRARY` |     `ON` | Install `libbasalt.so` with the package |
| `BASALT_WRAPPER_MARCH`                 | detected | Match Basalt's compiled architecture    |

Use an existing Basalt checkout with `-DBASALT_ROOT=/path/to/basalt`. The setup
script otherwise builds a pinned revision for reproducibility. On constrained
systems it builds only the Basalt library components used by this package and
limits compilation to two jobs. Set `BASALT_BUILD_JOBS` explicitly if you want
to trade more memory for a faster first build.

The setup script uses the existing `third_party/basalt` checkout without
modifying it, or clones `git@github.com:liuming706/basalt.git` on branch
`feat/ros2_bag` when the checkout is missing. For a newly cloned checkout it
applies the ROS 2 patches and core-only manifest configuration, then passes the repository's
vcpkg overlay explicitly to CMake. It verifies that the installed Basalt headers
contain Mei registration and JSON serialization support. The checkout must have
The existing checkout may be on any branch or have local changes; its source,
Git state, submodules, and `vcpkg.json` are left unchanged. CMake may still
create or update the separate `build/relwithdebinfo` directory. If an older build is
detected, remove `third_party/basalt/build/relwithdebinfo` and rerun
`scripts/setup_basalt.sh`.

Offline rosbag2 mode streams the selected image and IMU messages with bounded
memory instead of caching the complete bag. Header-time replay uses a 100 ms
reorder window by default (`bag_reorder_window_ns`); use
`bag_preserve_record_order:=true` when recorded storage order must be preserved.
The wrapper also disables Basalt's realtime frame dropping during offline
playback so pure stereo VO receives every visual frame.

## Status

This is research software, not a certified navigation or safety system.
Accuracy depends on calibration, synchronization, lighting, motion, scene
texture, and compute headroom. Validate the complete sensor and estimator setup
for your platform before using its output for control.

## License

BSD 3-Clause. Basalt carries the same license; attribution and patch details
are in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
