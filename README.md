# Indoor SLAM（bxi_rc_slam）

基于 **Ubuntu 22.04 / ROS 2 Humble / Livox MID360** 的室内建图、三维重定位与二维导航工作区。
Point-LIO 提供激光惯性里程计，FreeDOM 生成过滤动态点后的静态地图，Scan Context
检索重定位初值，small_gicp 验证并持续校正位姿，Nav2 负责规划、路径跟踪和避障。

正式机器人由 `bxi_rc_ros2.service` 启动本项目的运行主管，App 通过 RC 网关切换模式。
本仓库提供 ROS 算法、接口及运行管理；App 和 REST/WebSocket 服务由外部 RC 工程提供。

## 项目组成

| 目录 | ROS 包名 | 职责 |
| --- | --- | --- |
| [`src/bxi_slam_manager`](src/bxi_slam_manager) | `bxi_slam_manager` | 静默启动、按需拉起算法、模式切换、进程及定位健康检查 |
| [`src/Point-LIO`](src/Point-LIO) | `point_lio` | 里程计、FreeDOM 静态地图、实时二维投影和建图控制 |
| [`src/small_gicp_relocalization`](src/small_gicp_relocalization) | `small_gicp_relocalization` | GICP 三维重定位、Scan Context 录制与自动初值检索 |
| [`src/bxi_nav`](src/bxi_nav) | **`nav`** | Nav2、导航接口适配、速度里程计和碰撞监测 |
| [`src/bxi_nav_interfaces`](src/bxi_nav_interfaces) | `bxi_nav_interfaces` | 运行模式、建图、定位和导航的消息、服务与 Action |
| [`src/livox_ros_driver2`](src/livox_ros_driver2) | `livox_ros_driver2` | Livox SDK2 驱动，发布雷达、IMU 和健康心跳 |

当前导航使用 **SmacPlanner2D + GoalRotationShimController + MPPIForward**。
Nav2 输出 `/cmd_vel`，经过 Collision Monitor 后输出 `/cmd_vel_safe`；底盘集成需使用安全输出。
导航 TF 链为 `map → odom → body_raw → base_link`：GICP 提供全局校正，Point-LIO
提供里程计及安装方向变换。`body_raw → lidar_mapping` 则供 FreeDOM 使用实际雷达外参。

## 环境与编译

### 前置依赖

- 已安装 ROS 2 Humble、编译工具、`colcon` 和 `rosdep`，并初始化 rosdep 数据库。
- 源码编译需要预先安装 **Livox SDK2** 的头文件及 `liblivox_lidar_sdk_shared.so`。
  `rosdep` 和本仓库的 `install.sh` 不负责安装 SDK2，详见[驱动说明](src/livox_ros_driver2/README.md)。
- PCL、Eigen、OpenMP、OpenCV、NumPy 和 Nav2 等依赖通过各包的 `package.xml` 声明。
- 启动脚本默认使用 CycloneDDS；图形调试需要 RViz，备用启动器需要 tmux：

```bash
sudo apt update
sudo apt install -y tmux ros-humble-rmw-cyclonedds-cpp ros-humble-rviz2
```

当前运行依赖要求 `tf2`、`tf2_msgs`、`tf2_ros` 至少为 **0.25.24**。
OTA 的依赖安装及版本检查由本项目的 [`scripts/postinstall.sh`](scripts/postinstall.sh) 维护。

### 开发构建

以下命令在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`small_gicp` 使用仓库内的 v1.0.1 源码压缩包，构建时校验 SHA256，无需从 GitHub 下载。
分发源码时保留完整的 [`vendor/`](src/small_gicp_relocalization/vendor/) 目录；系统依赖和
Livox SDK2 仍需提前准备。若使用已有 small_gicp 源码，可向 `colcon build` 传入
`--cmake-args -DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=/absolute/path/to/small_gicp`。

按模块构建时注意：`src/bxi_nav` 的包名是 `nav`，`src/Point-LIO` 的包名是 `point_lio`。
例如构建导航及其工作区依赖：

```bash
colcon build --packages-up-to nav --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 运行模式

Manager 启动后处于 `idle`，不自动加载历史地图。App 请求对应模式后才启动算法：

| 模式 | 服务中的 `mode` 值 | 行为 |
| --- | --- | --- |
| `idle` | `0` | 停止算法；已启动的 Livox 默认待机 300 秒后关闭 |
| `new_mapping` | `1` | 启动 Livox、Point-LIO、FreeDOM 和 SC，等待建图 Action |
| `navigation` | `2` | 加载配套 PCD/YAML，启动 Point-LIO、GICP 和 Nav2 |
| `extend_mapping` | `3` | 在父地图中重定位，再开始续建；保存为新的地图版本 |

导航和续建需提供 `map_id`、`pcd_path`、`yaml_path`，启动后先进入 `localizing`。
模式请求返回 `accepted=true` 只表示请求被接受；定位是否成功应检查
`/slam/runtime/status` 和 `/nav/relocalization_status` 中的 `localized`。
正式 RC 网关按定位状态限制运动目标；直接使用 ROS 接口调试时，需先确认定位成功且
Nav2 生命周期节点已激活。

主管持续检查子进程、雷达数据流和定位健康度，异常时停止管线并进入 `error`。
进程组登记文件由 `BXI_SLAM_PROCESS_REGISTRY` 指定，root 默认使用
`/run/bxi/slam-processes.json`，用于异常重启后的旧进程清理。

## 本地建图与导航

### 准备终端环境

以下操作适用于开发机或正式服务已停止的机器人。先检查：

```bash
systemctl is-active bxi_rc_ros2.service
```

输出 `active` 时使用正式 App 操作。运行本地 Manager、`start.sh` 或手动算法栈前，
应先停止正式服务，避免两套进程同时使用雷达、话题和 TF。

每个调试终端都在仓库根目录加载相同环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
RC_ENV_FILE="${BXI_RC_ENV_FILE:-/opt/bxi/bxi_rc_ros2/env.conf}"
if [ -r "$RC_ENV_FILE" ]; then
  set -a
  source "$RC_ENV_FILE"
  set +a
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
```

ROS Domain 和 DDS 网络配置以 RC 的 `env.conf` 为准；文件不存在时使用当前 shell
环境。跨终端、跨机器通信需保持 `ROS_DOMAIN_ID`、RMW 和 DDS 网络配置一致。

### 1. 启动主管

设置本地工作区根目录，使建图输出使用当前仓库中的路径：

```bash
export BXI_INDOOR_SLAM_ROOT="$PWD"
export BXI_POINT_LIO_SOURCE_DIR="$PWD/src/Point-LIO"
ros2 launch bxi_slam_manager quiet_bringup.launch.py
```

默认雷达配置为安装包内的 `MID360s_config.json`。当前源配置使用主机 IP
`192.168.1.51`、雷达 IP `192.168.1.199`，应按实际网络配置。
使用其他配置文件时，在上述 launch 命令后追加
`livox_config_path:=/absolute/path/to/MID360.json`。

此时只有主管在线；`idle` 下没有点云、地图或 Nav2 节点属于正常现象。

### 2. 新建地图

在另一个已加载环境的终端中切换模式，并发送建图任务：

```bash
ros2 service call /slam/runtime/set_mode bxi_nav_interfaces/srv/SetRuntimeMode \
  "{request_id: 'mapping-1', mode: 1}"

ros2 action send_goal /mapping/build bxi_nav_interfaces/action/BuildMap \
  "{map_name: 'floor_1', session_id: 'session-1', base_map_id: ''}" --feedback
```

`new_mapping` 只准备算法进程，`/mapping/build` 才开始地图会话。地图名限 1–64 个
英文字母、数字、下划线或短横线。Action 在建图期间持续运行；移动机器人采集场景，
通过 `/map` 查看实时二维底图。

### 3. 保存地图

保留建图 Action 终端，在另一终端保存：

```bash
ros2 service call /mapping/save bxi_nav_interfaces/srv/SaveMap \
  "{map_name: 'floor_1'}"
```

成功后建图 Action 完成，响应返回 `map_pgm_path`、`map_yaml_path`、`map_pcd_path`。
**使用响应中的实际路径**；输出位于 `src/bxi_nav/maps/.staging/<内部会话ID>/`，
包含 `floor_1.pgm`、`floor_1.yaml`、`map.pcd` 和 `map.pcd.scdb`。
FreeDOM 的冻结快照默认写到 `src/Point-LIO/PCD/scans.pcd`。

正式 App 流程由 RC 网关把暂存文件发布到版本化地图目录；单独调用 ROS 保存接口
只生成暂存结果，不会自动完成 RC 的地图登记。

### 4. 使用已有地图导航

将路径替换为刚保存的配套文件或正式地图版本中的文件：

```bash
ros2 service call /slam/runtime/set_mode bxi_nav_interfaces/srv/SetRuntimeMode \
  "{request_id: 'navigation-1', mode: 2, map_id: 'floor_1', pcd_path: '/absolute/path/to/map.pcd', yaml_path: '/absolute/path/to/floor_1.yaml'}"

ros2 topic echo --once /slam/runtime/status
ros2 topic echo --once /nav/relocalization_status
ros2 lifecycle get /controller_server
```

每次新的模式操作使用新的 `request_id`，同一 ID 用于同一请求的幂等重试。
SC 数据库可用时自动尝试初始定位；确认 `localized: true` 和 Nav2 `active` 后，
再通过 App 或 [`/nav/goto`](docs/app-interface.md) 发送目标。
旧地图或自动定位未成功时，可通过 App、RViz 的 **2D Pose Estimate** 或 `/nav/init`
给出人工初值；服务返回成功后仍需等待定位状态确认。

续建使用 `mode: 3`，定位成功后再发送带父 `base_map_id` 的 `/mapping/build`。
父地图目录默认在 `/var/lib/bxi/maps`，并需配套的地图元数据；仅有散落的 PCD/YAML
不足以完成该续建流程。续建没有启动 Nav2，人工初值使用 `/initialpose`。

### 5. 停止

```bash
ros2 service call /slam/runtime/set_mode bxi_nav_interfaces/srv/SetRuntimeMode \
  "{request_id: 'idle-1', mode: 0}"
```

返回 `idle` 后主管继续在线，Livox 按待机策略关闭。结束本地主管时，在其终端按 `Ctrl+C`。

## 分节点调试与备用启动器

### 手动启动导航链路

先停止前述主管及其算法，加载相同终端环境，再在四个终端分别执行：

```bash
# 终端 1：雷达，可追加 user_config_path:=/absolute/path/to/MID360.json
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

```bash
# 终端 2：里程计及 TF；扫描投影由导航 launch 提供
ros2 launch point_lio point_lio_with_mapping_control.launch.py \
  mapping_control:=false mapping_scan:=false rviz:=false
```

```bash
# 终端 3：三维定位
ros2 launch small_gicp_relocalization small_gicp_relocalization_launch.py \
  prior_pcd_file:=/absolute/path/to/map.pcd
```

```bash
# 终端 4：Nav2、地图服务、扫描投影、导航接口和碰撞监测
ros2 launch nav indoor_navigation_launch.py \
  map:=/absolute/path/to/map.yaml autostart:=true rviz:=false
```

手动启动时由各终端的 `Ctrl+C` 结束进程。需要可视化时将导航的 `rviz` 改为 `true`。
常用导航参数如下：

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `map` | 空 | 必须显式传入二维地图 YAML |
| `autostart` | `false` | 自动激活生命周期节点，正常导航应设为 `true` |
| `rviz` | `true` | 启动项目内的 RViz 配置，无桌面环境时关闭 |
| `use_sim_time` | `false` | 使用仿真时钟 |
| `controller_visualize` | `false` | 发布 MPPI 轨迹，供 RViz 调试 |

若要单独调试建图，可直接启动 `point_lio_with_mapping_control.launch.py`，保留默认
`mapping_control:=true` 和 `mapping_scan:=true`，通过 `mapping_output_dir`、
`mapping_pcd_input_path`、`map_store_root` 覆盖输出和父地图路径，再调用建图接口。
这些路径参数属于 Point-LIO launch，静默主管 launch 不透传它们。

### tmux 启动器

根目录 `start.sh` 在四个窗格直接拉起 Livox、Point-LIO、GICP 和 Nav2，绕过 Manager。
它要求已有一对匹配的地图：

```bash
NAV_MAP=/absolute/path/to/map.yaml \
RELOCALIZATION_MAP=/absolute/path/to/map.pcd \
./start.sh
```

`NAV_MAP` 默认指向仓库内的 `src/bxi_nav/maps/maps.yaml`；`RELOCALIZATION_MAP`
必须提供。仓库示例二维地图没有配套 PCD，不能仅凭它完成重定位。
脚本使用安装包内默认雷达配置；自定义雷达配置或无桌面调试可使用上述分节点方式。

按 `Ctrl+B` 再按 `D` 脱离 tmux，进程继续运行。停止备用启动器：

```bash
./stop.sh
```

`stop.sh` 会停止匹配到的 SLAM Manager 及其子进程，并关闭 `indoor_slam` tmux 会话，
因此也应仅在正式服务已经停止时使用。

## 地图、定位与配置

### 地图产物

| 文件 | 用途 |
| --- | --- |
| `*.yaml` + 对应 `*.pgm` | Nav2 二维底图；YAML 的 `image` 指向配套 PGM |
| `map.pcd` | FreeDOM 完整静态点云，供三维重定位与续建使用 |
| `map.pcd.scdb` | 与 PCD 内容绑定的 Scan Context 描述库，供自动重定位使用 |

保存时先冻结 FreeDOM 和 SC，再由同一份静态 PCD 生成最终二维地图，使实时底图与
保存结果使用同一投影逻辑。当前保存路径由 FreeDOM 和 `mapping_control_node.py`
完成；根目录 `pcd2pgm_headless*`、`scans_nav2_map.cfg` 保留为独立转换工具及安装检查资产。

移动或复制地图时应保留配套文件。SC 库缺失、损坏、为空库或与 PCD 内容不匹配时，
定位器等待人工初值；旧 PCD 不会自动生成 SC 观察库。自动候选需经过 GICP 质量检查和
多次扫描确认，检索到候选不等于定位成功。

默认二维投影为 100 × 100 m、0.05 m 分辨率、原点 `(-50, -50)`。有可信地面支撑时，
先归一局部地面高度再裁剪障碍；新建使用 `odom`，续建使用父地图的 `map` 坐标。
FreeDOM 基于重复观测过滤动态点，长时间静止或离开后未被再次观测的人体仍可能留下残影；
导航 `/scan` 则使用实时观测处理动态障碍。

详细原理及限制见 [FreeDOM 地图](docs/FREEDOM_MAPPING.md)和
[Scan Context 自动重定位](docs/SCAN_CONTEXT_LOCALIZATION.md)。

### 主要配置入口

| 配置 | 作用 |
| --- | --- |
| [`MID360s_config.json`](src/livox_ros_driver2/config/MID360s_config.json) | 主机/雷达 IP、端口及驱动配置 |
| [`mid360.yaml`](src/Point-LIO/config/mid360.yaml) | 雷达/IMU 话题、外参、点云过滤及里程计发布 |
| [`freedom_mapping.yaml`](src/Point-LIO/config/freedom_mapping.yaml) | 静态地图融合、观测范围及动态点过滤 |
| [`point_lio_with_mapping_control.launch.py`](src/Point-LIO/launch/point_lio_with_mapping_control.launch.py) | 建图输出路径、栅格尺寸/原点、安装方向 TF |
| [`small_gicp_relocalization_launch.py`](src/small_gicp_relocalization/launch/small_gicp_relocalization_launch.py) | GICP 与 SC 匹配阈值、定位有效期和 TF 校正 |
| [`nav2_smac_mppi_params.yaml`](src/bxi_nav/config/nav2_smac_mppi_params.yaml) | 规划器、控制器、代价地图和目标容差 |
| [`scan_params.yaml`](src/bxi_nav/config/scan_params.yaml) | 导航点云转二维激光的高度和距离范围 |
| [`collision_monitor_params.yaml`](src/bxi_nav/config/collision_monitor_params.yaml) | 近障停车/减速区域和传感器超时 |

## 常用检查与排障

先确认当前模式，再检查对应的数据和节点：

| 检查项 | 命令 |
| --- | --- |
| 主管模式与错误 | `ros2 topic echo --once /slam/runtime/status` |
| 雷达数据 | `ros2 topic hz /livox/lidar`、`ros2 topic hz /livox/imu` |
| 里程计点云 | `ros2 topic hz /cloud_registered` |
| 建图进度 | `ros2 topic echo --once /mapping/status` |
| 三维定位 | `ros2 topic echo --once /nav/relocalization_status` |
| 动态扫描 | `ros2 topic hz /scan` |
| 地图信息 | `ros2 topic echo --once --qos-durability transient_local /map --field info` |
| 导航控制器 | `ros2 lifecycle get /controller_server` |
| 局部/全局 TF | `ros2 run tf2_ros tf2_echo odom base_link`、`ros2 run tf2_ros tf2_echo map base_link` |

- **无点云**：`idle` 下正常；算法已启动时检查 MID360 网络配置、驱动日志、
  `/livox/lidar` 和 `/livox/imu`，再排查 Point-LIO。
- **地图未刷新或保存失败**：确认已发送 `/mapping/build`，查看 FreeDOM 的 `tf_skips`
  和 Python 的 `[map_diag]` 日志；检查输出目录权限与保存服务返回的错误。
- **一直处于 `localizing`**：检查 PCD/YAML 是否属于同一地图、SC 库是否可用；必要时
  给人工初值，再等待 `localized=true`。仅有 `/cloud_registered` 不能证明全局定位成功。
- **Nav2 不规划或不运动**：检查 `autostart`、`/map`、`map → base_link`、`/scan`
  和碰撞监测；核对底盘接收的是 `/cmd_vel_safe`。
- **终端看不到节点**：核对是否 source 当前工作区，以及 ROS Domain、RMW、DDS 网卡配置
  是否与运行进程一致。

## 部署与开发约定

源码部署到机器人使用：

```bash
sudo ./install.sh
```

该命令检查转换器与 small_gicp 源码包，清理根目录 `build/`、`log/` 及目标安装目录，
然后以 Release、`BUILD_TESTING=OFF`、merge-install 方式编译，默认安装到
`/opt/bxi/bxi_rc_slam/install`。`BXI_SLAM_INSTALL_DIR` 可覆盖目标，
`SMALL_GICP_SOURCE_DIR` 可指定本地 small_gicp 源码。日常开发使用前面的 `colcon build`。

源码部署前需确认 `pcd2pgm_headless` 与主机架构一致：仓库提供 `.x86_64` 和 `.aarch64`
版本，`install.sh` 会实际执行入口文件做参数检查。部署 ARM64 源码包时，可先在仓库根目录执行：

```bash
install -m 755 pcd2pgm_headless.aarch64 pcd2pgm_headless
```

OTA 运行依赖归本项目的 `scripts/postinstall.sh` 所有；新增运行依赖需同步维护该脚本，
不能依靠其他工程代为安装。SLAM 安装及 OTA 后置脚本不改写 RC 的 `env.conf`。

第一方测试源码及仅测试依赖不随当前源码分发。本地回归放在 `src/*/test/`
或 `src/*/tests/` 中并确保已忽略；修改代码后构建受影响的生产包并执行相应检查。
远端 `192.168.88.162` 的临时构建仅使用 `/home/bxi/bxi_rc_build_tmp`，构建前清理、
构建后移除并核实；操作 `/opt` 属于正式部署。

## 相关文档

- [App 与 ROS 接口](docs/app-interface.md)：导航、建图、状态、消息与服务定义。
- [FreeDOM 静态地图与二维投影](docs/FREEDOM_MAPPING.md)：过滤、续建、投影和保存行为。
- [Scan Context 自动重定位](docs/SCAN_CONTEXT_LOCALIZATION.md)：描述库、接受条件及兼容性。
- [优化整合记录](docs/SELECTIVE_OPTIMIZATIONS.md)：既有改动范围和历史验证边界。
- [仓库开发约定](AGENTS.md)：构建、测试、提交与部署要求。
