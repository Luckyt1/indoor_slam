# FreeDOM 静态地图与二维投影

建图使用同一份三维静态地图生成实时 App 底图和保存的导航底图：

```text
Point-LIO /cloud_registered + 同时间戳 LiDAR TF
  → freedom_mapping_node（FreeDOM 动态点过滤、完整静态地图）
  → 每个建图会话独立的 /mapping/static_cloud/session_<内部ID的hex>
  → mapping_control_node.py（高度裁剪、XY 栅格投影）
  → 实时 /map → App nav.map

保存：冻结 FreeDOM → 同一快照的 map.pcd
                    → 共用投影函数 → PGM/YAML → 地图管理与 Nav2 static_layer
```

Point-LIO 不再累计、保存另一份未过滤的 PCD。二维控制节点不再维护逐帧
占用/空闲计数，不再运行 `pcd2pgm_headless`、合并旧 PGM 的障碍，也不再在
保存时用二维“鬼影”规则反向删除 PCD。投影保留原有栅格去噪选项。

App 消息格式不变，无需为此重装 App。App 的激光/点云叠加层仍显示实时
观测；Nav2 的 `/scan` 动态障碍层继续使用实时观测，所以行人仍参与实时避障。
FreeDOM 基于多次空间观测判断动态点，并非人体识别；长时间静止的人，或离开后
原位置没有再次被有效射线观测，可能暂时留在静态地图中。

## 坐标与续建

- 新建使用 `odom` 坐标，续建使用已有地图的 `map` 坐标。
- Point-LIO 发布 `body_raw → lidar_mapping`，包含实际 LiDAR/IMU 外参，
  时间戳与估计器输出一致。FreeDOM 按每帧时间查询 TF，将已配准云还原到
  LiDAR 坐标后生成射线。缺少该时间的 TF 时跳过并记录日志，不使用最新 TF 替代。
- 续建直接导入父地图 `map.pcd`，不将整张父地图伪装成一次雷达扫描。
  只有新观测确认空闲的历史体素会被移除，未重新观测的历史表面保留。
- 父地图 JSON 只用于继承尺寸、分辨率和原点；旧二维障碍像素不再并入新投影。
  原父地图文件不改写，保存的是新的完整过滤地图。
- PCD 本身没有 ROS frame 字段，父 PCD 必须属于对应地图坐标。

## 默认参数

FreeDOM 参数位于 `src/Point-LIO/config/freedom_mapping.yaml`：

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `input_topic` | `/cloud_registered` | 当前帧配准云 |
| `sensor_frame` | `lidar_mapping` | 实际射线原点与姿态 |
| `process_hz` / `snapshot_hz` | 5 / 2 Hz | 融合频率上限 / 完整快照发布频率 |
| `sensor.min_range` / `max_range` | 0.2 / 20 m | 单次观测范围 |
| `sensor.min_z` / `max_z` | -4 / 4 m | FreeDOM 观测高度范围 |
| `freedom.sub_voxel_size` | 0.05 m | 静态点子体素尺寸 |
| `freedom.counts_to_free` / `counts_to_revert` | 3 / 20 | 空闲/恢复证据阈值 |
| `freedom.num_threads` | 2 | 算法工作线程数 |

二维投影默认仍为 100 × 100 m、5 cm 分辨率、原点 (-50, -50)。
在有可信地面支撑的区域，先将局部地面归一到 `--ground-reference-z=-1.30 m`，
再应用障碍高度范围 **[-0.8, 0.3] m**，即默认保留离地 **0.5～1.6 m** 的障碍证据。
地面参考独立于 `--free-z-min/max`；调整空闲高度带不会改变障碍参考。
续建可按原有机制扩展边界，容量仍为
4,000,000 格。超出二维范围的点保留在三维地图中，诊断会统计投影越界点。
空白像素仍沿用原系统的 free 表示；本次没有改变未知区域策略。

FreeDOM 与 Point-LIO 分进程，处理队列深度为 1，避免地图提取阻塞里程计。
完整静态地图越大，提取、传输、投影和存储成本越高；实际刷新频率可能低于上限。

## 局部地面高度参考

固定世界 Z 裁剪会在地图倾斜或局部高度变化时漏掉墙体。共享投影函数现在仅从
当前完整静态快照估计地面，不使用机器人当前 Z，也不累积旧障碍像素：

- 默认按世界坐标中的 0.5 m 粗格取低 10% 高度候选；
  `--ground-cell-size` 可调，实际不小于 0.5 m 和输出栅格分辨率。
- 候选附近 ±0.1 m 内至少有 6 个点，且 XY 两个方向都有空间分布，
  避免把墙底的一条线当成地面。
- 候选及相邻格必须提供至少约 1.25 m² 的有效二维覆盖面积。
  使用面积而非格子个数，防止小桌面因平移跨格就被当成地面。
- 仅借用相邻粗格中可信的较低地面。未知区域保持原有绝对高度规则，
  诊断分别统计 `points_ground_supported`、`points_ground_fallback`。
- 地面粗格临时网格超过 1,000,000 格时回退，避免稀疏远点触发过大内存分配。

这项处理只改变二维投影，不修正 Point-LIO 位姿、TF 或保存的三维 PCD。
地面缺失、孤立大水平平台与真实地面无法仅凭 XYZ 可靠区分；相邻格取较低值
也可能将陡坡或台阶边缘保留为障碍。现场仍需确认墙体、桌面和通道保留情况，
平地上的异常高度/姿态漂移应另行诊断，不能用投影补偿证明里程计已经准确。

## 会话与保存

App 继续调用 `/mapping/build`、`/mapping/pause`、`/mapping/save`、
`/mapping/clear_terrain`。控制节点协调 FreeDOM 与 Point-LIO：

- 每次建图生成独立内部 UUID 和快照话题，外部会话 ID 可以重复。
- 暂停停止 FreeDOM 融合；恢复会忽略暂停期间排队的旧帧。
- 保存等待当前处理完成并冻结快照；后到点云不能改写该快照。
- PCD 写入失败后保持冻结，重试保存同一快照，不回退到原始点云。
- 控制操作串行执行；重复请求遇到正在执行的控制操作会返回 busy，不会清理下一次会话。
  RPC 超时后保留未决请求屏障，直到旧请求实际完成才允许开始或修改下一次会话。
- 保存控制器逐字节复制过滤 PCD，再读取该副本投影；最终实时二维帧与 PGM 使用同一结果。
- 清除地形直接删除 FreeDOM 中机器人周围指定半径内的点，再发布整图。
  后续真实观测可重新加入该区域的点。

日志包括 `FreeDOM session=... input=... processed=... tf_skips=... errors=...`
和 `points=... revision=... process_ms=...`；Python 的 `[map_diag]` 记录
完整快照接收、投影越界/高度过滤、地图发布及校验和。排查停刷时同时检查两者。

## 验证与依赖

原始算法来自本地 `tang_nav3D_study` 的已移植 FreeDOM，来源、MIT 许可及
本次适配记录见 `src/Point-LIO/third_party/freedom/NOTICE.md`。
参考项目未修改。新增 OpenCV 运行库及 Python/ROS 运行依赖已列入本仓库
`scripts/postinstall.sh`，OTA 无需依赖其他工程代为安装。

构建（已加载 ROS 2 Humble 和工作区依赖）：

```bash
colcon build --packages-up-to point_lio
```

移除测试源码前，本地回归已覆盖 FreeDOM 动态残影移除、历史地图导入保护、清除后重新观测、精确 TF、
会话隔离、暂停/保存重试，以及整图投影替换和 PCD/PGM 一致性。
这些 ROS 集成验证已在独立 localhost domain 完成，上传源码不再包含测试目录。
部署后仍需通过现场行人走动和墙面保留测试确认实际效果。

局部高度参考已通过 35 项离线回归，包括整体高度平移/倾斜、不同高度区域和
续建边界变化、纯地面、低噪点、小桌面平移/旋转、台阶、无地面时的兼容回退、
空快照清图以及实时/保存一致性。临时测试脚本已在验证后移除，不随源码上传。
