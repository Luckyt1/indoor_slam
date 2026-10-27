# Livox ROS 2 driver

This BXI fork targets **ROS 2 Humble** and live Livox SDK2 devices. The upstream
MIT license remains in [LICENSE.txt](LICENSE.txt). Configuration files and the
`CustomMsg` / `CustomPoint` message definitions keep their existing interfaces.

## Build

For a source build, install ROS 2 Humble and Livox SDK2 first. CMake requires the
SDK headers and `liblivox_lidar_sdk_shared.so`. The release workflow builds SDK2
and bundles its runtime library; `install.sh` expects the SDK to be installed.
From the ROS workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select livox_ros_driver2
source install/setup.bash
```

`package.xml` and `launch_ROS2/` are the canonical manifest and launch directory.
No manifest copying, build wrapper, or ROS edition flags are required.
First-party test sources and test-only build dependencies are excluded from this
upload.

## Launch and supported modes

For the existing MID360 configuration:

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

Use `--show-args` to inspect a launch file without starting hardware. All existing
launch names and arguments in `launch_ROS2/` are retained, including
`user_config_path` and `publish_freq`. Keep the configuration appropriate to the
robot network; this cleanup does not change any IP addresses.

| Node parameter | Supported values |
| --- | --- |
| `xfer_format` | `0`: `sensor_msgs/msg/PointCloud2`; `1`: `livox_ros_driver2/msg/CustomMsg` |
| `data_src` | `0`: live lidar input |
| `output_data_type` | `0`: ROS 2 topic output |
| `multi_topic` | `0`: shared lidar/IMU topics; nonzero: per-device topics |
| `publish_freq` | Clamped to the existing 0.5–100 Hz range |

Unsupported cloud formats, offline data sources, and direct bag output fail with
a parameter-specific error before SDK initialization. `lvx_file_path` remains a
recognized launch parameter but does not enable offline input. Use the normal
ROS 2 bag tools separately when recording or replaying ROS topics.

The default pointcloud and IMU topics are `livox/lidar` and `livox/imu`; a namespace
can qualify them. `/livox/health` is an absolute heartbeat topic emitted after a
pointcloud publish. Pointcloud history depth is 2 with reliable delivery; IMU
QoS and message timestamps remain unchanged.
