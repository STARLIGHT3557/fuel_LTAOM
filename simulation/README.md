# FUEL + MID360 + PX4 SITL 仿真

本分支使用工程自带的三个室内场景和 MID360 插件，复用 `src/` 中的 FUEL、
任务管理器、桥接和几何控制器。无需安装 XTDrone，也不依赖用户的 Gazebo 模型缓存。
PX4 由使用者单独配置，本仓库不包含 PX4 源码、固件或 Gazebo 二进制插件。

## 环境

本机验证基线：Ubuntu 20.04、ROS Noetic、Gazebo Classic 11、PX4 v1.12.3。
其他 PX4 版本尚未验证；当前脚本要求 `Tools/sitl_gazebo/models` 和
`build/px4_sitl_default/build_gazebo` 的目录布局。

已有 ROS Noetic 后，可安装仿真及规划编译依赖：

```bash
sudo apt-get update
sudo apt-get install build-essential cmake pkg-config libgazebo11-dev \
  ros-noetic-gazebo-ros-pkgs ros-noetic-mavros ros-noetic-mavros-msgs \
  ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-rostest \
  libnlopt-dev libnlopt-cxx-dev python3-numpy python3-yaml python3-jinja2
```

在外部 PX4 工程中准备好 `px4_sitl_default` 和对应的 Gazebo Classic 插件。
本工程检查并复用它们，不重新构建或修改外部 PX4。

```bash
export PX4_ROOT="$HOME/PX4-Autopilot"
# 非默认构建目录可以另设：
# export PX4_BUILD_DIR="$PX4_ROOT/build/px4_sitl_default"
bash simulation/check_env.sh
```

也可以将 `simulation/config.local.sh.example` 复制成 `config.local.sh`，
在其中设置机器专用路径；该文件不会上传。

## 编译与启动

在工程根目录执行：

```bash
bash simulation/build.sh
bash simulation/run.sh
```

`simulation/run.sh` 默认启动 `indoor4`，并启用 Gazebo GUI、RViz 和 LTAOM；
运行会话默认为 `save`，最大速度/加速度为 `1.0 m/s`、`0.4 m/s²`。
需要临时覆盖时仍可在命令后传入 ROS launch 参数，例如 `gui:=false` 或 `session:=load`。

脚本根据自身位置定位资源，可从其他工作目录调用。不需要 Livox SDK、真实雷达、
Faster-LIO 或串口飞控。Catkin 的临时源码入口在 `simulation/build/workspace/src`，
仅用符号链接复用当前工程代码；真实源码不会复制两份。
编译输出、生成的模型、PX4 运行参数、ROS 日志均位于 `simulation/` 的忽略目录中。

仿真专用探索配置将 MID360 点云写入地图的最大射线距离设为 `40 m`，与传感器量程一致；
实飞共享配置保持原值。FUEL 的虚拟天花板已关闭（`virtual_ceil_height=-1.0`），场景中的
实体几何和地图探索高度边界仍按各自配置生效。

无 Gazebo 图形窗口时，可以仍开启 RViz；RViz 会显示 indoor4 的静态迷宫墙体、
实时雷达命中点和 FUEL 已构建的占据地图：

```bash
bash simulation/run.sh scene:=indoor4 gui:=false rviz:=true max_vel:=1.0 max_acc:=0.4
```

`gui:=false` 只关闭 Gazebo GUI，不会自动把世界模型变成 FUEL 占据地图。RViz 中的
`indoor4 Gazebo scene` 是由仿真世界墙体生成的静态几何；`FUEL occupancy` 则从无人机
激光扫描后逐步生成。第一次 `session:=save` 是创建新地图，不会在启动时加载已有地图。
需要完全无图形界面时才同时设置 `rviz:=false`。
仿真的 FUEL 栅格地图 Z 范围为 `[-1, 5] m`，与实飞默认的 `[-70, 80] m` 分开设置；
不要在 Gazebo 的 6 m 高地图中使用实飞的 `ground_height=-70`。

当前仅支持一架 `/iris_0`，使用 PX4 instance 0、MAVLink TCP 4560、UDP 14540/14580。
启动前结束已有的同实例仿真。`ROS_MASTER_URI`、`GAZEBO_MASTER_URI` 可用于独立的
ROS/Gazebo 测试，但不会改变上述 PX4 端口。

## 多次运行复用地图

`bash simulation/run.sh` 默认使用 `session:=save`：不加载旧地图，返航到家或调用
`/fuel/stop` 后保存 FUEL 占据地图和拼接后的世界坐标点云。显式使用 `session:=fresh`
时不读写先验地图；之后以相同场景、出生位置和地图尺寸运行 `session:=load`，启动时载入
占据地图并继续向点云追加新扫描：

```bash
bash simulation/run.sh scene:=indoor3 session:=save
# 结束/停止任务并确认终端出现 map save 日志后，关闭本次仿真
bash simulation/run.sh scene:=indoor3 session:=load
```

默认文件位于 `simulation/runtime/maps/map_prior/occ_map.bin` 和
`simulation/runtime/maps/map_prior/merged_map.pcd`。`FUEL_SIM_RUNTIME` 是启动脚本进程中的
环境变量，不会自动传到另一个终端；从工程根目录检查默认文件可运行
`ls -lh simulation/runtime/maps/map_prior`。可通过 `map_prior_dir:=/path/to/data`
更换存储根目录；`fresh` 不触碰这些文件。`load` 要求两个先验文件均有效，且会校验
占据图尺寸和原点，不匹配时启动失败而不会退化成空地图。保存采用临时文件替换，避免
中断写入破坏已有文件。仿真默认由 `dense_pcd_accumulator` 单独生成 `merged_map.pcd`：
它订阅 Gazebo 原始 `/iris_0/mid360/points` 和当前对齐里程计，按雷达外参逐帧变换并累积，
不再经过 Faster-LIO 的 `point_filter_num: 3` 抽稀；保存和加载时按 `dense_pcd_voxel_leaf`
（默认 0.1 m）做体素降采样，并在内存点数超过 `dense_pcd_compact_max_points`（默认 1000 万）
时周期性压缩，避免文件随每次飞行无限膨胀。已知区域默认跳过累积（复用 `skip_known_cloud`），
只有点或射线采样落在 UNKNOWN 体素的帧才追加。该节点只接管 `merged_map.pcd`，不改变 FUEL
占据图、LTAOM 先验或其它点云话题。需要恢复旧行为时可传 `dense_pcd_enabled:=false`。PCD 按当前对齐里程计的世界坐标直接拼接，因此再次
运行必须保持场景和局部坐标原点一致。FUEL 自己保存的 PCD 只是点云累积，不负责跨任意初始位姿
重定位。仿真启用 `lio_enabled:=true` 时，前端定位与去畸变由 Faster-LIO 提供；未启用时
使用 PX4 局部里程计。独立的 LTAOM/PCL 后端可另外执行历史地图匹配和位姿图校正，具体见下文。

**地图分辨率必须一致**：当前仿真使用 0.2 m 分辨率，地图网格为 `400×320×30`。
旧版 0.1 m 地图（`800×640×60`）不能直接 `session:=load`，否则 SDFMap 会报告网格
尺寸不匹配，规划器无法正常启动。升级到 0.2 m 时，先备份旧地图，再运行一次默认
`session:=save` 并完成任务保存；之后才能使用 `session:=load` 复用新地图。本机原有
0.1 m 地图备份在 `simulation/runtime/maps/map_prior_res0p1_backup/`。

**FUEL 与 LTAOM 先验分开检查**：FUEL 的 `occ_map.bin` / `merged_map.pcd` 和 LTAOM 的
`ltaom/map_prior/{descriptors.pcd,plane_all.pcd,clouds_corrected.pcd}` 是独立数据。首次
`session:=save` 时，FUEL 使用 MAVROS 本地里程计执行探索；同时启动 LTAOM 仅记录/生成下一次
重定位所需先验，不把 LTAOM 校正用于 FUEL 控制。返航到家或手动停止时，两套地图都会保存。
后续 `session:=load` 才会启用 LTAOM 位姿校准门控。

## 可选 LTAOM / PCL 回环后端

通过 `bash simulation/run.sh`，`session:=save` 与 `session:=load` 默认启动 LTAOM 后端；
`fresh` 默认不启动。直接调用 `simulation.launch` 时，`ltaom_enabled` 默认仍为 `false`。
使用 `run.sh` 时会按 `session` 自动选择对齐后的 FUEL 坐标系和里程计话题；若直接调用
`simulation.launch` 并设置 `ltaom_localize:=true`，还必须显式传入
`fuel_world_frame:=ltaom_map odom_topic:=/ltaom/odom_aligned`。
首次 `save` 时 FUEL 使用标准 MAVROS `map` 坐标执行探索，LTAOM 后端只为后续重定位构建先验。
在后续 `load` 中，LTAOM 匹配历史地图并校正坐标；校正完成后只解除 FUEL 的启动门控，
继续保留 `std_loop` 回环检测与 GTSAM 位姿图优化。`ltaom_odom_adapter` 持续接收前端注入和
回环修正并发布对齐里程计；探索规划始终由 FUEL 独立执行，不会额外启动第二套 LIO 前端。

```bash
# 首次运行：FUEL 探索，后台记录 LTAOM 重定位先验，并保存两套先验
bash simulation/run.sh scene:=indoor4 session:=save

# 后续运行：先对齐历史地图，随后继续实时注入回环修正并由 FUEL 探索
bash simulation/run.sh scene:=indoor4 session:=load
```


`load` 模式与第一次运行使用相同出生位置和局部坐标原点，因此 LTAOM 会以“同原点对齐”
启动：`ltaom_odom_adapter` 直接发布对齐后的历史地图坐标里程计并把 `/ltaom/localized`
置为 `true`；GTSAM 位姿图固定首帧，并拒绝与当前位姿偏差超过 0.75 m / 20° 或高度低于
0.5 m 的历史回环，避免地面悬停时的错误回环把整幅地图拉偏。无人机起飞后，与已访问
区域一致的 LTAOM 回环仍会实时修正里程计漂移并保持在地图内。

`load` 且 `lio_enabled:=true` 时，`ltaom_odom_adapter` 输出的是经过历史地图回环修正的
Faster-LIO 位姿（与首次 LIO 建图同一坐标来源），并用该位姿和 MAVROS 位姿动态计算
`ltaom_map -> map` 的控制变换。这样第二次运行的扫描点云能与首次 LIO 占据图保持在
同一坐标系，不会因为两套里程计漂移不同而把已加载的旧栅格逐步抹掉。

仿真所有会话默认使用 `sdf_map/clear_miss_threshold=5`：已占据体素必须被连续 5 帧自由
射线穿过，才会按原 log-odds 规则被清除；中间一旦再次命中则重新计数。这样既不会因为
单条射线擦出假缺口，也保留了误占据栅格（如位姿修正后的重影）在连续观测下被逐渐纠正的
能力。需要恢复原始“单次 miss 即更新”的行为可在启动时追加 `clear_miss_threshold:=1`。

仿真默认启用已知区域跳过建图（`map_ros/skip_known_cloud=true`）：`map_ros` 每帧先检查
点云落点以及传感器到点的射线路径是否经过 UNKNOWN 体素；如果整帧只落在已知区域，则跳过
本次 SDFMap 融合（也不会向旧 PCD 累积），避免漂移位姿在已知墙体上叠加第二层栅格。
一旦视野中出现未知区域恢复融合。可追加 `skip_known_cloud:=false` 关闭该门控；
`skip_known_cloud_stride` 控制参与检查的点云抽稀步长（默认 1，即逐点检查）。
`load` 时必须等 `/ltaom/localized` 变成 `true`，任务管理器才会授权探索。全视场定位点云通过
`/fuel/cloud_localization` 发布；定位之前 `/fuel/cloud_world` 不进入 FUEL 地图。成功后启动终端
定位成功后，std_loop 回环检测、GTSAM 优化和 adapter 会继续运行；通过不断更新的 PCL 前端
与 PGO 校正来抑制飞行过程中的位姿漂移；FUEL 始终消费同一套 Faster-LIO 前端输出。
若 `localized` 长时间为 false，检查三个 LTAOM 先验文件、`/fuel/cloud_localization` 频率以及
`simulation/runtime/maps/ltaom/lc_debug.txt` 和 `opt_debug.txt` 是否出现当前运行的新关键帧、
回环与 PGO 日志。点云频率正常不代表重定位已成功。

当前 Gazebo 仿真在 `lio_enabled:=true` 时以 Faster-LIO 作为定位/去畸变前端：LTAOM 与
FUEL 共用同一份 Faster-LIO 输出，LTAOM 负责历史回环与 PGO 修正；未设置 `lio_enabled` 时
才退回到 MAVROS 局部里程计。
使用独立 FUEL / LTAOM 会话时，可明确指定：

```bash
bash simulation/run.sh scene:=indoor4 session:=load ltaom_session:=load
```

真实 FASTER-LIO 顶点话题可通过修改 `ltaom_backend.launch` 中的 `raw_odom_topic`、
`body_odom_topic` 和 `cloud_topic` 接入。

## 离线查看已保存的 PCD

仿真退出后，在工程根目录运行以下命令即可启动点云发布器和预配置 RViz，不需要重新
启动 Gazebo 或 PX4：

```bash
bash simulation/view_saved_map.sh
```

默认查看 `simulation/runtime/maps/map_prior/merged_map.pcd`。
也可以传入其他 PCD 文件路径：

```bash
bash simulation/view_saved_map.sh /absolute/path/to/map.pcd
```

RViz 会自动显示 `/saved_map/points`，Fixed Frame 为 `map`。关闭 RViz 或在启动终端按
`Ctrl+C` 退出。

## 场景、速度和边界

默认场景为 `indoor4`。场景生成时移除保存状态和 GUI；如场景包含装饰箭头则移除，
如包含天花板则固定，并统一使用 ODE 物理引擎。

| `scene` | 场景 | Gazebo 出生 XY / m | Gazebo 水平探索范围 / m |
| --- | --- | --- | --- |
| `indoor2` | 带家具的房屋 | `[-2.5, 1.0]` | X `[-7.6, 7.6]`，Y `[-5.4, 5.4]` |
| `indoor3` | 上下两区、收窄通道、两个菱形障碍 | `[-3.0, -2.0]` | X `[-6.5, 7.0]`，Y `[-5.5, 13.7]` |
| `indoor4` | master 的 `indoor4.world` 迷宫 | `[0.0, -1.0]` | X `[-29.5, 28.5]`，Y `[-26.0, 26.0]` |

出生 Z 为 0.2 m；水平探索边界按出生点转换到 MAVROS 局部 ENU。
飞行高度范围为 MAVROS 局部 Z `[0.5, 2.0]` m。
`spawn_x/y` 和六个 `box_min/max_*` 可覆盖；传入的边界值使用 MAVROS 局部坐标。
indoor4 的水平探索范围已按迷宫墙体范围扩大：X 约为原宽度的 2 倍，Y 在不越过场景墙体范围的前提下尽量扩大。使用新地图前应确认出生位置和探索边界适合该场景。

最大速度和加速度在 `ros/fuel_xtdrone_sim/launch/simulation.launch` 中设置，
仿真默认最大速度/加速度为 `1.0 m/s`、`0.4 m/s²`；可在启动命令中覆盖，无需重新编译。
仿真地图分辨率为 0.2 m。FUEL 将障碍膨胀半径向上取整到整格，因此仿真单独覆盖为
0.2 m（1 格）；共享实飞配置仍为 0.5 m，避免为仿真通道调整实飞安全距离。
若使用自定义 `exploration_config` 覆盖参数，请保留这一差异并在 RViz 检查障碍膨胀图。

## 起飞与探索

探索器只有在找到至少一个具有可行视点的前沿时才会继续探索。未知区域本身不等于可覆盖
前沿：它需要与已知空闲体素相邻，并满足探索边界、障碍距离和视点可见性条件。若任务很快
因 `EXPLORATION_DONE` 返航，应结合 `/fuel/mission_status`、`/planning_vis/frontier`、
`/planning_vis/viewpoints` 和 `/sdf_map/occupancy_local_inflate` 检查原因；不能只凭 RViz
中仍有未知区域就判断是电量返航或规划器卡住。

定位使用仿真 GPS/EKF 经 MAVROS 输出的局部位姿，没有运行 Faster-LIO。
在 QGroundControl 中解锁并起飞到约 1.2 m，悬停稳定后切换 OFFBOARD。
本机 PX4 的自动起飞需要保持地面站心跳，脚本不关闭断链处置。
仿真配置中的悬停推力 0.707 适用于当前 Iris，不是实机 P600 的参数。

确认控制器为 `HOLD/CLOSED_LOOP`，再点击 RViz 的 **2D Nav Goal**，或在另一个终端执行：

```bash
source simulation/devel/setup.bash
rostopic echo -n 1 /iris_0/mavros/state
rostopic echo -n 1 /uav_controller/fsm_status
rosservice call /fuel/start '{}'
rosservice call /fuel/stop '{}'
rosservice call /fuel/return_home '{}'
```

当前分支首次找不到可覆盖前沿即结束探索，并按任务管理器逻辑返航。
默认返航点为 MAVROS 局部 `[0,0,1]` m；FUEL 不自动降落或上锁。
退出用启动终端的 Ctrl+C；飞机仍在飞行时先由操作者降落。

## 雷达和显示

`ros/fuel_xtdrone_sim/config/sensor.yaml` 统一配置物理安装、桥接外参及雷达视场。
默认下倾 15°、位置 `[0.13,0,0.23]` m、10 Hz、20000 个扫描方向每三个取一个。
原始点云只含有限有效命中点，不把无回波方向编码成远端点。
扫描为瞬时测距，没有完整模拟逐点运动畸变和真实反射噪声。
Iris 模板、机体网格、GPS 和 Gazebo 插件仍来自外部 PX4。

仿真使用 360° 水平视场的 MID360；探索期间保留完整周向点云输入，使建图与 FUEL 的
360° 雷达可见性模型一致。实飞仍使用 `src/fuel_bridge/config/view_crop.yaml` 的 90°
机头视场裁剪，仿真覆盖配置不会影响实飞。仿真也单独将障碍膨胀从共享配置的 0.5 m
覆盖为 0.2 m，以免 0.2 m 地图分辨率下取整为 3 格、堵死迷宫窄道。
RViz 的 `Exploration area` 为黄色边界框，话题 `/fuel/exploration_bounds`。

## 检查与来源

```bash
python3 simulation/ros/fuel_xtdrone_sim/test/test_config.py
source simulation/devel/setup.bash
python3 simulation/ros/fuel_xtdrone_sim/test/check_live.py
```

资源完整性由 `check_env.sh` 自动检查；启动时清理其他工作区的 ROS/Gazebo 资源路径，
并禁用在线模型下载。具体来源与版本见 [SOURCES.md](SOURCES.md)，
迁移后的实际验证记录见 [VALIDATION.md](VALIDATION.md)。
