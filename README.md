# bxi_rc_slam

Indoor SLAM 是一套基于 ROS 2 Humble 的室内定位与导航工作区，当前主要面向 Livox MID360 激光雷达。系统组合了 Livox 驱动、Point-LIO 里程计、small_gicp 重定位和 Nav2 导航，用于室内建图、重定位和自主导航实验。

新建地图会同步保存 Scan Context 描述库，供启动和定位失效时自动检索初值，再由 GICP
验证。旧地图仍可手动给初值。使用方式与限制见 [SC 自动重定位](docs/SCAN_CONTEXT_LOCALIZATION.md)。

本轮性能与稳定性改动的范围见[优化整合说明](docs/SELECTIVE_OPTIMIZATIONS.md)。

## 5 分钟快速开始

> 适用于 Ubuntu 22.04 + ROS 2 Humble 的开发机或离线排障。开始前请连接并上电
> Livox MID360，并确认正式服务已停止：

```bash
systemctl is-active bxi_rc_ros2.service
```

如果输出 `active`，不要运行 `start.sh`；正式环境请直接使用 App 切换建图或导航模式。

### 1. 安装依赖并编译

在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### 2. 启动

```bash
./start.sh
```

脚本会打开一个 `indoor_slam` tmux 会话，分别显示雷达驱动、Point-LIO、
GICP 和 Nav2。按 `Ctrl+B`，再按 `D` 可以退出界面但保持系统运行。

二维导航默认使用 `src/bxi_nav/maps/maps.yaml`；重定位必须指定与其配套的 PCD：

```bash
RELOCALIZATION_MAP=/absolute/path/to/map.pcd ./start.sh
```

如需换图，请成对指定二维地图和重定位地图：

```bash
NAV_MAP=/absolute/path/to/map.yaml \
RELOCALIZATION_MAP=/absolute/path/to/map.pcd \
./start.sh
```

### 3. 验证

新开一个终端，确认节点和主要数据流已就绪：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 node list
ros2 topic hz /cloud_registered
```

`/cloud_registered` 持续有频率输出即表示雷达与里程计链路正常。导航时还可检查
`/scan` 和 `/map`。

### 4. 停止

```bash
./stop.sh
```

到这里已完成最小可运行流程。需要分节点排障时查看[手动启动](#手动启动)；
对接 App 或运行模式时查看 [`docs/app-interface.md`](docs/app-interface.md)。

## 项目组成

| 模块 | 路径 | 作用 |
| --- | --- | --- |
| Livox 驱动 | `src/livox_ros_driver2` | 启动 MID360 并发布点云/自定义雷达消息 |
| Point-LIO | `src/Point-LIO` | 激光惯性里程计，输出机器人位姿和注册点云 |
| small_gicp_relocalization | `src/small_gicp_relocalization` | 基于点云地图的重定位 |
| Nav2 导航 | `src/bxi_nav` | 启动地图服务器、Nav2、点云转激光和 RViz |
| 运行时主管 | `src/bxi_slam_manager` | 静默启动，并按 App 请求切换建图、3D 重定位、导航和续建模式 |
| 导航控制器 | Smac State Lattice + MPPI | `GoalRotationShimController` 包装唯一的 `MPPIForward` 控制器；不提供 DWB 或 Omni 回退 |
| 地图转换器 | `pcd2pgm_headless` + `scans_nav2_map.cfg` | 保存地图时把 PCD 转成 Nav2 栅格地图 |

## 环境要求

推荐环境：

```bash
Ubuntu 22.04
ROS 2 Humble
Livox MID360
```

常用依赖：

```bash
sudo apt update
sudo apt install -y \
  tmux \
  python3-numpy \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-tf2-ros
```

如果使用 `rosdep`，可以在工作区根目录执行：

```bash
rosdep install --from-paths src --ignore-src -r -y
```

## 编译

机器人上的部署入口是仓库根目录的 `install.sh`（需要 root），它会编译整个
工作区并安装到 `/opt/bxi/bxi_rc_slam/install`：

```bash
sudo ./install.sh
```

`small_gicp` 默认使用仓库内
`src/small_gicp_relocalization/vendor/small_gicp-v1.0.1.tar.gz` 离线编译，
`install.sh` 不会临时从 GitHub 拉取它。打包或拷贝仓库到机器人时需要保留整个
`vendor/` 目录；ROS、PCL、Eigen 等系统依赖仍需提前安装。如果要使用本机已有的
small_gicp 源码，可显式覆盖：

```bash
sudo env SMALL_GICP_SOURCE_DIR=/absolute/path/to/small_gicp ./install.sh
```

开发环境可直接在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

只编译导航包：

```bash
colcon build --packages-select nav
source install/setup.bash
```

## 一键启动

正式环境由 `bxi_rc_ros2.service` 启动轻量的 `bxi_slam_manager`。Manager 启动后
处于 `idle` 静默模式，不加载历史地图，也不启动 Point-LIO、GICP 或 Nav2；
Livox 驱动同样按需启动。App 通过运行模式接口请求后，Manager 才拉起对应算法栈：

| 模式 | 行为 |
| --- | --- |
| `new_mapping` | 启动 Point-LIO 和实时 2D 栅格，边扫描边建图 |
| `navigation` | 加载地图 bundle，启动 Point-LIO、3D GICP 和 Nav2；定位成功前禁止运动目标 |
| `extend_mapping` | 在父地图 3D 重定位成功后续建，保存为不可变子版本 |
| `idle` | 停止按需算法进程；Livox 默认待机 300 秒后关闭，主管保持在线 |

主管每秒检查算法子进程、Livox 数据流与 3D 定位状态。定位状态超过 5 秒未更新、
定位持续丢失超过宽限时间，或任一算法子进程异常退出时，系统会停止整条管线并
进入 `error`。按需进程组记录在
`BXI_SLAM_PROCESS_REGISTRY` 指定的位置（root 默认
`/run/bxi/slam-processes.json`），主管异常重启时会先清理旧进程组。

所有子进程继承 RC 的 Domain 与 CycloneDDS 配置。正式服务运行期间不要执行
`start.sh`，也不要并行手动启动另一套 `ros2 launch`。

仅在离线排障、且正式服务已经停止时，可以使用备用 tmux 启动器。该脚本不经过
Manager，而是在四个窗格中直接启动 Livox、Point-LIO、GICP 和 Nav2，并使用仓库内
置的 `src/bxi_nav/maps/maps.yaml` 作为默认二维地图。启动时还必须指定与二维地图配套
的重定位 PCD：

```bash
RELOCALIZATION_MAP=/absolute/path/to/map.pcd ./start.sh
```

可通过 `NAV_MAP` 覆盖二维地图。两份地图文件都必须在启动前存在：

```bash
NAV_MAP=/absolute/path/to/map.yaml \
RELOCALIZATION_MAP=/absolute/path/to/map.pcd \
./start.sh
```

`start.sh` 优先读取 RC 的正式环境文件：

```bash
/opt/bxi/bxi_rc_ros2/env.conf
```

它不会硬编码或创建独立 `ROS_DOMAIN_ID`；环境文件不存在时继承当前 shell 的
ROS/DDS 环境。

备用启动器使用 `livox_ros_driver2` 包内安装的默认 MID360 配置。如需指定其他雷达
配置，请使用下文的手动启动方式并传入 `user_config_path`。

停止：

```bash
./stop.sh
```

`stop.sh` 会先尝试优雅停止匹配到的 SLAM Manager 及其子进程，再关闭
`indoor_slam` tmux 会话；不会关闭当前用户的其他 tmux 会话。因此也只能在正式
服务已经停止时使用。

## 手动启动

如果需要分开排查，可以按顺序手动启动。

终端 1，雷达驱动：

```bash
set -a; source /opt/bxi/bxi_rc_ros2/env.conf; set +a
source install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

指定雷达配置时：

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py \
  user_config_path:=/absolute/path/to/MID360.json
```

终端 2，Point-LIO（含 App 建图控制接口）：

```bash
set -a; source /opt/bxi/bxi_rc_ros2/env.conf; set +a
source install/setup.bash
ros2 launch point_lio point_lio_with_mapping_control.launch.py
```

终端 3，重定位（必须指定与二维地图配套的 PCD）：

```bash
set -a; source /opt/bxi/bxi_rc_ros2/env.conf; set +a
source install/setup.bash
ros2 launch small_gicp_relocalization small_gicp_relocalization_launch.py \
  prior_pcd_file:=/absolute/path/to/map.pcd
```

终端 4，导航：

```bash
set -a; source /opt/bxi/bxi_rc_ros2/env.conf; set +a
source install/setup.bash
ros2 launch nav indoor_navigation_launch.py map:=/absolute/path/to/maps.yaml
```

## 导航启动说明

导航入口：

```bash
ros2 launch nav indoor_navigation_launch.py \
  map:=/absolute/path/to/maps.yaml autostart:=true
```

主要功能：

| 节点 | 作用 |
| --- | --- |
| `static_transform_publisher` | 发布 `body_raw -> base_link` 静态变换 |
| `nav2_map_server` | 加载 2D 栅格地图 |
| `nav2_lifecycle_manager` | 自动激活地图服务器 |
| `navigation_direct_cmd_vel_launch.py` | 启动唯一的 Smac + MPPI 栈，不经过 velocity smoother |
| `pointcloud_to_laserscan_node` | 将 `/cloud_registered` 转为 `/scan` |
| `rviz2` | 打开 Nav2 默认 RViz 配置 |

常用 launch 参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map` | 空（必须显式传入） | Nav2 栅格地图 yaml 的完整路径 |
| `use_sim_time` | `false` | 是否使用仿真时间 |
| `autostart` | `false` | 是否自动激活生命周期节点 |
| `rviz` | `true` | 是否启动 RViz |

## 地图文件

当前导航地图位于：

```bash
src/bxi_nav/maps/maps.yaml
src/bxi_nav/maps/maps.pgm
```

地图参数示例：

```yaml
image: maps.pgm
mode: trinary
resolution: 0.050000
origin: [-21.000000, -15.000000, 0.000000]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

导航 launch 没有可用的默认地图，手动启动时必须显式传入地图路径：

```bash
ros2 launch nav indoor_navigation_launch.py map:=$(pwd)/src/bxi_nav/maps/maps.yaml
```

## 从 PCD 生成 Nav2 地图

PCD 到 Nav2 栅格地图的转换由仓库根目录的 `pcd2pgm_headless` 可执行文件完成，
转换流水线定义在 `scans_nav2_map.cfg`。建图结束保存地图时，
`mapping_control_node`（`src/Point-LIO/scripts`）会自动调用它，把保存的
PCD 转成配套的 `.pgm`/`.yaml` 栅格地图，一般无需手动执行。

手动转换示例（在期望的输出目录下执行）：

```bash
/path/to/pcd2pgm_headless --headless <input.pcd> \
  --config /path/to/scans_nav2_map.cfg \
  --save-point-cloud map.pcd
```

## 常用检查命令

查看节点：

```bash
ros2 node list
```

查看话题：

```bash
ros2 topic list
```

检查点云：

```bash
ros2 topic hz /cloud_registered
```

检查激光：

```bash
ros2 topic hz /scan
```

检查 TF：

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

查看地图信息：

```bash
ros2 topic echo --once /map --field info
```

## 常见问题

### RViz 没有点云或地图

先确认对应话题是否存在：

```bash
ros2 topic list
```

再确认 RViz 的 Fixed Frame 是否和 TF 树一致，常用 frame 包括 `map`、`odom`、`base_link`。

### Nav2 无法规划

优先检查：

```bash
ros2 lifecycle nodes
ros2 topic echo --once /map --field info
ros2 run tf2_ros tf2_echo map base_link
```

常见原因是地图未加载、TF 不连通、定位还没有收敛，或 `/scan` 没有数据。

### 找不到地图文件

显式传入地图路径：

```bash
ros2 launch nav indoor_navigation_launch.py map:=$(pwd)/src/bxi_nav/maps/maps.yaml
```

也可以重新编译并 source：

```bash
colcon build --packages-select nav
source install/setup.bash
```

### 多机或多终端通信异常

确认所有终端使用同一个 `ROS_DOMAIN_ID`：

```bash
echo $ROS_DOMAIN_ID
```

正式环境当前使用 `22`，但本项目不再硬编码该值；以
`/opt/bxi/bxi_rc_ros2/env.conf` 为唯一配置源。

SLAM 的安装、OTA 后置钩子及启动脚本不改写该文件。RC OTA 虽然整体替换目录，
但默认把旧 `env.conf` 复制到新目录；本机文件顶部 `BXI_OTA_RESET_ENV=0`
（或未配置）保留配置，设为 `1` 才在下次 RC 更新恢复全部默认配置，开关随之回到 `0`。
单独更新 SLAM 不触发重置。SLAM 改在大脑运行时，RC 本机配置可设为：

```ini
BXI_OTA_RESET_ENV=0
CYCLONEDDS_URI=file:///home/bxi/cyclonedds_shm.xml
BXI_INDOOR_SLAM_ENABLED=0
```

修改原有同名项并保留其他配置；上述 RC 配置保留策略需使用包含该修复的 RC 发布包。

## 开发备注

修改导航参数：

```bash
src/bxi_nav/config/nav2_smac_mppi_params.yaml
src/bxi_nav/config/collision_monitor_params.yaml
```

修改导航 launch：

```bash
src/bxi_nav/launch/indoor_navigation_launch.py
src/bxi_nav/launch/navigation_direct_cmd_vel_launch.py
```

修改地图：

```bash
src/bxi_nav/maps/maps.yaml
src/bxi_nav/maps/maps.pgm
```

每次修改 C++ 代码后重新编译：

```bash
colcon build --packages-select nav
source install/setup.bash
```
