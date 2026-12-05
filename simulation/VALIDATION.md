# simulation 分支迁移验证

日期：2026-11-05。目标工程：`prometheussuperp600gazebo` 的新分支 `simulation`。
原 `master` 保留为 `8db27b7`；源码取自 `uav_explore` 的 `971b1c6` 工作快照，
包含当时暂存的 RViz 边界周期刷新修复和本地三个场景接入。

本记录早于 `indoor4` 地图替换：下表中的 `indoor4` 运行结果针对原 XTDrone 迷宫，
不代表当前从 `fuelgazebo-master` 导入的 `indoor4.world` 已通过实际仿真验证。

## 环境与编译

- Ubuntu 20.04.6 LTS、ROS Noetic、Gazebo Classic 11.15.1。
- 外部 PX4 v1.12.3，Gazebo 子模块 `822050a7ab6fd87972e59f16312f451bce217a56`。
- `bash simulation/build.sh` 在全新的 `simulation/build`、`simulation/devel` 中成功编译。
- 仿真编译仅复用当前工程中的 FUEL、bridge、任务管理器、消息和控制器源码，
  不编译 Livox SDK、Faster-LIO 或真实硬件驱动。
- 模型检查覆盖 11 个 world/model 文件、352 个 URI 引用，以及家具网格引用的贴图。
- `ASSET_MANIFEST.json` 中 31 个外部资源文件的 SHA-256 均一致。
- 5 项传感器/场景配置测试通过，包含三个场景碰撞几何保留、静态天花板和外参一致性。
- 三个场景的完整 launch 参数展开成功，出生点转换和探索边界均符合场景配置。

## 实际运行

使用独立 ROS master 11329、Gazebo master 11349，逐个启动后关闭。
运行时资源路径仅包含本工程、外部 PX4 和系统 Gazebo，关闭在线模型下载，
没有设置 XTDrone 路径或添加用户 Gazebo 模型缓存路径。

| 场景 | 原始点云单帧有效点数示例 | 当帧距离范围 / m | 结果 |
| --- | --- | --- | --- |
| indoor2 | 6592 | 0.850～39.543 | 家具场景加载、PX4 连接、定位、点云、出生点和边界均通过 |
| indoor3 | 6658 | 0.849～35.280 | 场景与传感器检查通过，短程飞行通过 |
| indoor4（原 XTDrone 地图） | 6643 | 0.845～25.317 | 原 XTDrone 地图加载、PX4 连接、定位、点云、出生点和边界均通过 |

每个场景均收到原始点云、桥接点云、传感器位姿、MAVROS 里程计和连接状态。
原始点云 frame 为 `mid360`，桥接与里程计 frame 为 `map`；点云有限且非空，
不包含零距离点或 40 m 无回波端点。边界 Marker 为 24 个端点的黄色立方框。

indoor3 飞行过程：

1. 等待定位、控制反馈和 MAVROS 参数同步完成。
2. 在本次仿真运行参数中设置起飞高度 1.2 m，AUTO.TAKEOFF 解锁并起飞。
3. 切换 OFFBOARD，控制器进入 `HOLD/CLOSED_LOOP`，观察悬停 10 秒。
4. 观察结束位置约 `[0.0023, 0.0164, 1.3606]` m（MAVROS 局部 ENU）。
5. 请求 AUTO.LAND，确认降落并上锁，再关闭测试仿真。

验证用临时节点维持本地仿真 GCS 心跳，没有关闭 PX4 的断链处置，未修改外部 PX4 源码。
飞行示例覆盖最大速度/加速度为 0.5 m/s、0.4 m/s²；仿真启动默认值为
1.0 m/s、0.4 m/s²。本次未触发完整探索，没有验证所有区域可达、整图覆盖率或实机飞行。

## 原工程保护

复制前记录原工程源码散列、Git HEAD、状态和暂存区散列，迁移后逐项比对。
原 `uav_explore` 的已有文件和暂存修改保持原样；所有整理、构建和运行验证发生在目标分支。
编译输出、日志、生成 SDF、PX4 运行参数和临时 Catkin 符号链接均由 Git 忽略。
