# 多次运行地图复用与 PCD 自动拼接操作指南

本文给出在 `fuelgazebo-simulation` 中完成「首次探索 → 保存地图 → 再次探索 → 加载地图 →
自动融合点云」的完整命令行步骤。整个过程只读写本工程内的地图文件，不修改
`uav_explore` 与 `fuel_sim_logs` 中的任何文件。

## 命令运行目录

以下命令均以工程根目录 `fuelgazebo-simulation/` 为当前目录。如果终端当前位于
`docs/`（例如提示符显示 `~/fuelgazebo-simulation/docs$`），先返回工程根目录：

```bash
cd ..
bash simulation/run.sh scene:=indoor4 session:=save
```

切回工程根目录后，本文其余命令块中的相对路径均可直接使用。每个新终端也需要先切到
工程根目录，再执行对应命令。

## 一、机制概览

仿真启动时新增 `session` 参数，三种取值：

| session | 启动时加载 | 任务结束时保存 | 用途 |
| --- | --- | --- | --- |
| `fresh` | 不加载 | 不保存 | 不读写先验地图 |
| `save`  | 不加载 | 保存占据图 + 点云 | 首次探索，落盘先验地图 |
| `load`  | 加载占据图 + 点云 | 保存占据图 + 点云 | 续用地图，并把本次点云拼入先验 |

`bash simulation/run.sh` 默认使用 `session:=save`；表中的 `fresh` 需显式指定。
底层 `fuel.launch` 的默认参数仍是 `fresh`。

- **LTAOM 后端**：`save/load` 模式默认启动，`fresh` 默认不启动。首轮 `save` 时 FUEL 使用
  MAVROS 本地坐标探索；LTAOM 只生成下一次定位需要的先验，不把位姿校正用于 FUEL 控制。
  后续 `load` 时先做历史地图重定位，定位成功后继续保留 PCL 回环检测、GTSAM 优化和
  odom adapter，只解除 FUEL 的启动门控；探索规划始终由 FUEL 独立执行。
  `ltaom_enabled:=false` 可关闭整个后端。
  `ltaom_session` 默认跟随 FUEL 的 `session`。
- **占据地图**：FUEL 的 SDF 占据图，文件为 `map_prior/occ_map.bin`。
- **点云地图**：`map_prior/merged_map.pcd` 由 `dense_pcd_accumulator` 生成，直接使用
  Gazebo 原始 `/iris_0/mid360/points` 和当前对齐里程计累积世界坐标点云；它绕过
  Faster-LIO 的 `point_filter_num: 3` 抽稀，只接管 `merged_map.pcd`，不影响 FUEL 占据图、
  LTAOM 先验或其它点云。加载与保存时按 `dense_pcd_voxel_leaf`（默认 0.1 m）体素降采样，
  每 1000 万点周期性压缩，避免文件无限增大；已知区域默认跳过（`skip_known_cloud`）。
  `load` 时先加载旧点云（同样降采样后加入内存），本次运行继续向其中追加，结束时整体写回，
  即「自动融合 PCD 地图」。
- **仿真视场**：MID360 仿真保留完整 360° 水平点云输入，与 FUEL 的 360° 雷达模型一致；
  实飞使用独立的 90° 机头视场裁剪配置，不受仿真配置影响。
- **仿真障碍膨胀**：仿真单独设为 0.2 m。地图分辨率同为 0.2 m，FUEL 将膨胀半径向上
  对齐到整格；共享实飞配置的 0.5 m 会实际扩 3 格（0.6 m），可能封死室内窄通道。
  此覆盖只供仿真使用，不降低实飞配置中的障碍余量。
- **LTAOM 先验**：与 FUEL 的占据图和 PCD 分开，保存在 `ltaom/map_prior/`，包括
  descriptors、planes 和 PGO corrected cloud。若这些文件缺失，加载模式无法匹配历史地图，
  定位适配器会一直等待。仿真中 std_loop 使用 50 ms 的点云/里程计时间配对容差。
  初始重定位使用桥接发布的 `/fuel/cloud_localization` 全视场点云；这条流不受 FUEL
  地图更新门控影响。`/fuel/cloud_world` 仍会等 `/ltaom/localized=true` 后才发布，避免未对齐
  点云污染已加载的 FUEL 地图。
- **同源里程计**：LIO 仿真模式下 `ltaom_odom_adapter` 输出修正后的 Faster-LIO 位姿而不是
  MAVROS 位姿，使第二次建图与首次 LIO 地图处于同一坐标系，避免旧栅格在飞经时被抹掉或
  整体偏移。
- **占据体素清除门限**：仿真默认 `sdf_map/clear_miss_threshold=5`。已占据体素必须被连续
  5 帧自由射线穿过，才按原始 log-odds 规则被清除；中间有命中则重置计数。这样单条射线
  不会在墙体上擦出假缺口，而位姿修正后错位的旧占据/重影也能在连续 free 观测下被纠正。
- **已知区域跳过建图**：仿真默认 `map_ros/skip_known_cloud=true`。每帧点云先检查落点和
  传感器到点的射线是否经过 UNKNOWN 体素；全为已知时跳过 SDFMap 融合，进入未知区域再
  恢复建图，从而避免已知区域因位姿漂移产生重复栅格。关闭时传 `skip_known_cloud:=false`。
- **定位后的实时矫正**：第二次 `load` 定位成功、最终 map transform 发布后，只解除探索门控，
  不关闭 `/ltaom_loop_detection` 和 `/ltaom_loop_optimization`；
  `/ltaom_odom_adapter` 继续接收新的 PGO 回环修正并发布对齐里程计，以抑制飞行漂移。
- **LTAOM 先验更新范围**：后续运行会继续更新 FUEL 的占据图和 `merged_map.pcd`，但由于定位后
  关闭了 LTAOM 检测/优化节点，`ltaom/map_prior/` 仍是首次 `save` 生成的定位先验，不会随
  后续探索扩展。重复运行应保持相同出生位置，并确保首次先验包含可用于重定位的共同区域。
- 保存通过 `std_msgs/Empty` 话题 `/save_occ_map` 触发，由 `mission_manager` 在以下时机发布：
  - 调用 `/fuel/stop` 停止任务；
  - 返航任务到达家点并稳定（进入 `HOME_HOLD`）。

默认地图根目录为 `simulation/runtime/maps`，因此从工程根目录查看完整文件路径：

```text
simulation/runtime/maps/map_prior/occ_map.bin
simulation/runtime/maps/map_prior/merged_map.pcd
```

`FUEL_SIM_RUNTIME` 由 `simulation/run.sh` 在启动进程内设置，不会自动出现在其他终端。
在另一个终端检查默认地图时，使用 `ls -lh simulation/runtime/maps/map_prior`；
若自定义了 `map_prior_dir`，则检查对应自定义目录。

可用 `map_prior_dir:=/path/to/dir` 覆盖根目录。

**分辨率兼容**：`occ_map.bin` 只能在相同地图尺寸、原点和体素分辨率下加载。当前 indoor4
仿真分辨率为 0.2 m，对应网格 `400×320×30`；之前的 0.1 m 地图 `800×640×60` 不可直接
加载。此时先以 `session:=save` 创建并保存一张当前分辨率的新图，确认 `occ_map.bin` 和
`merged_map.pcd` 都保存成功后，再启动 `session:=load`。保留旧图时请先复制到其他目录；
本机原先的 0.1 m 地图已备份在 `simulation/runtime/maps/map_prior_res0p1_backup/`。
不要直接删除唯一的先验地图来处理分辨率不匹配。

> **重要**：本文命令使用 `scene:=indoor4`，即从 master 的 `indoor4.world` 导入的迷宫地图；
> `indoor3` 仍是原有场景。
> 点云按世界坐标直接拼接，`load` 复用地图时必须保持以下条件一致，
> 否则新点云会与旧点云错位：场景（`scene`）、出生位置（`spawn_x/y`）、探索边界
> （`box_min/max_*`）以及地图尺寸（`map_size_x/y/z`）。占据图加载还会校验体素尺寸和
> 原点，不匹配会在启动阶段报错退出，不会退化成空地图。之前用 `indoor3` 保存的先验地图
> 不要用于 `indoor4`；首次使用迷宫时请先以 `session:=save` 创建对应先验地图。

---

## 二、一次性准备

### 1. 设置外部 PX4 路径

```bash
export PX4_ROOT="$HOME/PX4-Autopilot"
# 若使用非默认构建目录：
# export PX4_BUILD_DIR="$PX4_ROOT/build/px4_sitl_default"
```

也可以把机器相关路径写入 `simulation/config.local.sh`（该文件不入库）。

### 2. 检查环境

```bash
bash simulation/check_env.sh
```

输出应以 `Environment OK: ...` 结尾。

### 3. 编译（首次或代码更新后）

```bash
bash simulation/build.sh
```

---

## 三、第一次探索并保存地图

### 1. 启动仿真（save 会话）

```bash
bash simulation/run.sh session:=save
```

首次飞行建议适当降低速度：

```bash
bash simulation/run.sh session:=save max_vel:=0.5 max_acc:=0.4
```

### 2. 起飞并进入 OFFBOARD

在 QGroundControl 中：

1. 解锁（Arm）；
2. 起飞到约 1.2 m 高度并悬停稳定；
3. 切换到 **OFFBOARD** 模式。

另开终端确认控制器与飞控状态：

```bash
source simulation/devel/setup.bash
rostopic echo -n 1 /iris_0/mavros/state
rostopic echo -n 1 /uav_controller/fsm_status
```

确认控制器为 `HOLD` / `CLOSED_LOOP` 后再继续。

### 3. 启动探索

方式 A：在 RViz 中点击 **2D Nav Goal**。

方式 B：命令行启动：

```bash
source simulation/devel/setup.bash
rosservice call /fuel/start '{}'
```

### 4. 结束并触发地图保存

方式 A：停止任务（推荐用于快速验证保存）：

```bash
source simulation/devel/setup.bash
rosservice call /fuel/stop '{}'
```

方式 B：让无人机返航，到家后自动保存：

```bash
source simulation/devel/setup.bash
rosservice call /fuel/return_home '{}'
```

### 5. 确认保存成功

在启动仿真所在终端，应依次看到类似日志：

```text
Session map save triggered (session=save, topic=/save_occ_map)
MapROS: saved occupancy map to .../map_prior/occ_map.bin
MapROS: saved merged PCD to .../map_prior/merged_map.pcd
```

也可以直接检查文件：

```bash
ls -lh simulation/runtime/maps/map_prior
# 期望看到 occ_map.bin 与 merged_map.pcd
```

确认保存完成后，在启动终端按 `Ctrl+C` 退出本次仿真。

---

## 四、第二次探索并加载 / 融合地图

### 1. 启动仿真（load 会话）

保持与第一次完全相同的 `scene`、出生位置、边界与地图尺寸：

```bash
bash simulation/run.sh scene:=indoor4 session:=load
```

启动阶段应看到加载日志：

```text
[SDFMap] loaded occupancy map from .../map_prior/occ_map.bin (... voxels)
MapROS: loaded prior PCD .../map_prior/merged_map.pcd (... points)
```

此时旧占据图和 PCD 已加载，但在定位前 FUEL 不接收扫描建图，也不会获准启动探索。

### 2. 起飞并进入 OFFBOARD

与第一次相同：解锁、起飞到约 1.2 m、切 OFFBOARD，确认
`/uav_controller/fsm_status` 为 `HOLD` / `CLOSED_LOOP`。

### 3. 启动探索

观察定位状态：

```bash
rostopic echo -n 1 /ltaom/localized
```

只有状态为 `true` 才表示坐标对齐完成；随后只解除 FUEL 的探索门控，LTAOM 回环检测、
优化节点和 odom adapter 会继续运行，以便探索过程中持续注入实时位姿修正。
启动终端会打印“定位成功，可以开始探索”。确认无人机已进入
OFFBOARD 且控制器状态正常后，可等待任务管理器自动启动，或手动调用：

```bash
source simulation/devel/setup.bash
rosservice call /fuel/start '{}'
```

定位未完成时不要手动绕过门控。成功开始后，本次扫描会追加到已加载的 `merged_map.pcd` 累积缓存。
load 定位期间，LTAOM 会将悬停时收到的扫描也用于构建关键帧，避免因 FUEL 等待定位、无人机
又没有移动而卡在无法生成定位关键帧的状态。

### 4. 结束并融合写回

```bash
source simulation/devel/setup.bash
rosservice call /fuel/stop '{}'
```

日志中出现：

```text
Session map save triggered (session=load, topic=/save_occ_map)
MapROS: saved occupancy map to .../map_prior/occ_map.bin
MapROS: saved merged PCD to .../map_prior/merged_map.pcd
```

此时 `merged_map.pcd` 已包含第一次与第二次两段点云（同坐标系拼接）。占据图与
点云均被覆盖更新，可继续以 `session:=load` 进行第三、第四次飞行，形成持续积累。

---

## 五、用 RViz 查看已保存的 PCD 点云

先结束仿真（在仿真启动终端按 `Ctrl+C`），然后在工程根目录运行：

```bash
bash simulation/view_saved_map.sh
```

脚本默认加载 FUEL 累积点云 `simulation/runtime/maps/map_prior/merged_map.pcd`，
启动 PCD 点云发布器和预配置 RViz，不需要重新启动 Gazebo 或 PX4。RViz 会显示
`/saved_map/points`，Fixed Frame 已设为 `map`。

若要查看其他 PCD 文件，可把文件路径作为参数传入，例如查看自定义地图目录中的合并点云：

```bash
bash simulation/view_saved_map.sh "$HOME/fuel_sim_data/map_prior/merged_map.pcd"
```

关闭 RViz 或在启动终端按 `Ctrl+C` 退出。该脚本要求工程已构建；若提示工作区尚未构建，
先运行 `bash simulation/build.sh`。此查看器针对普通场景点云使用；LTAOM 的
`ltaom/map_prior/clouds_corrected.pcd` 是包含关键帧和内部标记的定位先验，不等同于
`merged_map.pcd`，不建议把它当作普通环境地图查看。

---

## 六、常用命令速查

```bash
# 环境与构建
bash simulation/check_env.sh
bash simulation/build.sh

# 启动（fresh / save / load）
bash simulation/run.sh scene:=indoor4 session:=save
bash simulation/run.sh scene:=indoor4 session:=load

# 运行时（另开终端先 source）
source simulation/devel/setup.bash
rosservice call /fuel/start '{}'
rosservice call /fuel/stop '{}'
rosservice call /fuel/return_home '{}'

# 状态确认
rostopic echo -n 1 /iris_0/mavros/state
rostopic echo -n 1 /uav_controller/fsm_status

# 查看已保存的地图文件（从工程根目录）
ls -lh simulation/runtime/maps/map_prior

# RViz 查看 FUEL 累积 PCD
bash simulation/view_saved_map.sh
```

---

## 七、自定义存储位置

```bash
export MAP_DATA="$HOME/fuel_sim_data"

# 第一次：保存
bash simulation/run.sh scene:=indoor4 session:=save map_prior_dir:="$MAP_DATA"

# 后续：加载并融合
bash simulation/run.sh scene:=indoor4 session:=load map_prior_dir:="$MAP_DATA"
```

文件将写入：

```text
$MAP_DATA/map_prior/occ_map.bin
$MAP_DATA/map_prior/merged_map.pcd
```

`fresh` 会话不触碰这些文件。

---

## 八、故障排查

| 现象 | 原因与处理 |
| --- | --- |
| `load` 启动即报错退出 | 占据图尺寸/原点与本次地图参数不一致，或 `occ_map.bin`/`merged_map.pcd` 缺失。确认 `scene`、`box_min/max_*`、`map_size_x/y/z` 与第一次一致，且两个文件都存在。 |
| `load` 启动后悬停，`/ltaom/localized` 一直为 `false` | 检查 `/fuel/cloud_localization` 是否有数据、三个 LTAOM 先验文件是否齐全，并确认 `lc_debug.txt` 是否出现本次运行的新关键帧。load 模式会把悬停扫描用于关键帧；若日志仍为空，说明点云未到达 LTAOM 或扫描/里程计时间戳无法在 50 ms 内配对。匹配前 `/fuel/cloud_world` 没有发布是预期行为，避免未对齐点云污染先验。 |
| 另一个终端执行 `ls "$FUEL_SIM_RUNTIME/..."` 却查到 `/maps/...` | `FUEL_SIM_RUNTIME` 仅由启动进程设置，未在当前终端定义。使用 `ls -lh simulation/runtime/maps/map_prior`，或检查 `map_prior_dir` 指定的路径。 |
| 保存后没有 `merged_map.pcd` | 本次会话未收到点云（`accumulated_cloud_` 为空）。确认传感器点云话题 `/fuel/cloud_world` 正常，且任务期间确有扫描输入。 |
| 保存后只有 `occ_map.bin` 没有点云日志 | 同上，检查是否有有效点云输入；也可在 RViz 中确认 `/fuel/cloud_world` 有数据。 |
| 未知区域仍很多但任务触发 `EXPLORATION_DONE` | 任务管理器因规划器没有可覆盖前沿而返航；未知体素不一定有已知空闲边界或可行视点。检查 `/planning_vis/frontier`、`/planning_vis/viewpoints` 和膨胀占据图；不要把它误认为电量返航。 |
| 仿真中很快没有可覆盖前沿 | 确认使用最新仿真配置，探索期间 MID360 点云应保留 360° 水平视场；在 RViz 对照 `/planning_vis/frontier`、`/planning_vis/viewpoints`、`/sdf_map/occupancy_local_inflate` 排查前沿和安全视点。 |
| 点云明显错位 | 第二次的 `scene`、出生位置或局部坐标原点与第一次不同。PCD 是无回环重定位的直接拼接，必须保持坐标一致。 |
| 想清空重来 | 删除 `map_prior` 目录，或改用新的 `map_prior_dir`，然后重新以 `session:=save` 开始。 |

> 说明：`bash simulation/run.sh` 的 `save/load` 模式默认启动 LTAOM；`fresh` 默认不启动。
> 设置 `ltaom_enabled:=false` 可关闭整个后端。
> 普通模式的占据图复用与世界坐标点云直接拼接不做跨任意初始位姿的回环重定位。
