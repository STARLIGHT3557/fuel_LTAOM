# MID360 + FUEL + PX4 自主探索工程（LTAOM/PCL 地图复用）

运行环境：**Ubuntu 20.04、ROS Noetic、PX4 1.14**。本工程使用机载端已有的 MID360 / Faster-LIO 定位和串口 MAVROS，启动 FUEL 自主探索、任务管理器与 `uav_controller`，支持占据栅格地图与世界系 PCD 点云的跨次保存、加载与增量拼接。

---

## 目录

1. [环境依赖与编译](#1-环境依赖与编译)
2. [系统架构与数据链路](#2-系统架构与数据链路)
3. [启动方式与参数覆盖](#3-启动方式与参数覆盖)
4. [起飞前检查清单](#4-起飞前检查清单)
5. [手持静态测试（不解锁，两轮）](#5-手持静态测试不解锁两轮)
6. [真机飞行测试（真正起飞，两轮）](#6-真机飞行测试真正起飞两轮)
7. [地图复用机制与一致性约束](#7-地图复用机制与一致性约束)
8. [任务命令：开始 / 停止 / 返航](#8-任务命令开始--停止--返航)
9. [应急处理](#9-应急处理)
10. [离线查看 PCD 点云](#10-离线查看-pcd-点云)
11. [飞行数据记录](#11-飞行数据记录)
12. [验收标准](#12-验收标准)
13. [常见问题](#13-常见问题)
14. [参数文件位置速查](#14-参数文件位置速查)

---

## 1. 环境依赖与编译

安装依赖：

```bash
sudo apt-get update
sudo apt-get install ros-noetic-mavros ros-noetic-mavros-msgs ros-noetic-pcl-ros \
  ros-noetic-cv-bridge ros-noetic-rostest libnlopt-dev libnlopt-cxx-dev \
  python3-numpy python3-yaml
```

在工程根目录编译（FUEL 规划源码直接位于 `src/fuel/`，无需下载 PX4 源码或编译 SITL）：

```bash
bash compile_fuel.sh
```

构建输出为 `build/fuel/`、`devel/fuel/`。编译后确认关键节点可执行文件存在：

```bash
ls -l devel/fuel/lib/fuel_bridge/
find devel/fuel/lib -type f -executable | grep -E 'fuel_bridge|mission_manager|exploration_node|traj_server|geometric'
```

应能看到 `fuel_bridge`、`mission_manager_node`、`ltaom_odom_adapter`，以及 `exploration_node`、`traj_server`、`geometric_controller_node`。不要在飞行现场首次编译。

---

## 2. 系统架构与数据链路

```text
MID360 → Faster-LIO → 去畸变 IMU 系点云 ─┐
Faster-LIO → 机载 EKF/位姿转发 → PX4 → MAVROS 定位 ┤
                                     ↓
                    fuel_bridge → 世界系点云 + 雷达位姿 → FUEL
                                                           ↓
                      任务管理器 ↔ 轨迹执行器 → fuel_bridge
                                                           ↓
                      uav_controller → MAVROS 姿态/推力 → PX4
```

规划器和控制器均使用 MAVROS 局部 ENU 坐标，统一世界系 `map`。

| 输入 / 输出 | 默认话题 | 用途 |
| --- | --- | --- |
| MAVROS 定位 | `/mavros/local_position/odom` | 规划、建图与控制共用 PX4 局部 ENU |
| 去畸变点云 | `/laserMapping/cloud_registered_body` | `PointCloud2`，实际在 LIO **IMU** 坐标系 |
| 世界系点云 | `/fuel/cloud_world`、`/fuel/cloud_hits_world` | 转换后的世界系点云 |
| 控制反馈 | `/mavros/local_position/pose`、`.../velocity_local` | 控制器位置、姿态、速度 |
| 飞控状态 | `/mavros/state`、`/mavros/extended_state` | 连接、解锁、模式、着陆状态 |
| 电量 | `/mavros/battery` | 低电量返航 |
| 控制器输入 | `/uav_controller/trajectory_setpoint` | bridge 转发的轨迹指令 |
| 控制阶段 | `/uav_controller/fsm_status` | 控制器状态机 |
| 任务状态 | `/fuel/mission_status`、`/fuel/planner_status` | 任务与规划器状态 |
| 探索边界 | `/fuel/exploration_bounds` | RViz 黄色边框 |
| 控制器输出 | `/mavros/setpoint_raw/attitude` | 姿态/推力目标 |

---

## 3. 启动方式与参数覆盖

完整系统在工程根目录启动，一条命令统一拉起 MAVROS、MID360/Faster-LIO、EKF 和 FUEL/控制器，`Ctrl+C` 统一停止：

```bash
bash start_realflight.sh
```

无图形环境：`bash start_realflight.sh rviz:=false`。所有 `realflight.launch` 参数都可在命令行用 `名称:=值` 临时覆盖，例如：

```bash
bash start_realflight.sh rviz:=false max_vel:=0.5 max_acc:=0.25
```

单独调试 FUEL（复用已运行的 MAVROS、定位和 EKF）使用 `bash fuel_realflight.sh`。

启动前接通雷达网线：主机网口 `192.168.1.50/24`，雷达地址 `192.168.1.199`。

---

## 4. 起飞前检查清单

```bash
source ./source.sh
rostopic echo -n 1 /mavros/state                  # connected: True
rostopic hz /laserMapping/cloud_registered_body    # 约 10 Hz
rostopic echo -n 1 /fuel/cloud_world/header        # frame_id 与 world_frame 一致（map）
rostopic echo -n 1 /mavros/local_position/odom     # 数值有限、随定位更新
free -h                                            # 内存充足
```

- [ ] MAVROS 已连接，点云有稳定速率，无明显噪点或机身“鬼影”；
- [ ] RViz 中点云、地图、探索边界、返航点位置正确、无错位；
- [ ] 返航点 `home_position` 为安全可到达的空闲位置，降落区域空旷。

---

## 5. 手持静态测试（不解锁，两轮）

不解锁、不起飞、不启动电机，仅手持无人机缓慢移动，验证建图、PCD 保存与跨次加载。建议使用独立目录，全程用绝对路径：

```bash
export MAP_DATA="$HOME/fuel_sim_logs/handheld_test"
mkdir -p "$MAP_DATA"
```

### 第一轮（save 建图）

终端 A：

```bash
bash start_realflight.sh session:=save map_prior_dir:="$MAP_DATA" rviz:=true
```

手持缓慢移动、改变朝向，让雷达看到稳定物体；终端 B 手动保存（地面测试无自动保存）：

```bash
source ./source.sh
rostopic pub -1 /save_occ_map std_msgs/Empty "{}"
ls -lh "$MAP_DATA/map_prior/occ_map.bin" "$MAP_DATA/map_prior/merged_map.pcd"
```

### 第二轮（load 复用）

将无人机放回同一位置、同一朝向，`Ctrl+C` 后终端 A 以 load 重启：

```bash
bash start_realflight.sh session:=load map_prior_dir:="$MAP_DATA" rviz:=true
```

确认启动日志已加载 `occ_map.bin` 与 `merged_map.pcd`、移动前 RViz 已显示旧地图；终端 B 再次保存：

```bash
source ./source.sh
rostopic pub -1 /save_occ_map std_msgs/Empty "{}"
ls -lh --time-style=long-iso "$MAP_DATA/map_prior/occ_map.bin" "$MAP_DATA/map_prior/merged_map.pcd"
```

---

## 6. 真机飞行测试（真正起飞，两轮）

> 须由有经验者在合法、空旷、受控场地执行，全程保持遥控器接管能力。首飞使用保守速度、低空、短时长。

### 起飞方式（二选一）

- **手动起飞**：解锁后手动起飞、稳定悬停，再切 OFFBOARD，控制器锁定切换位置进入 HOLD；
- **地面自动起飞**：先解锁，再尽快切 OFFBOARD。依次执行起转 → 平滑上升到 `takeoff_height` → 稳定悬停，随后按配置自动开始探索。

### 第一次飞行（save）

```bash
bash start_realflight.sh session:=save rviz:=true
```

确认 `OFFBOARD`、`armed: True`、控制器闭环正常后开始探索（自动探索可省略）：

```bash
rosservice call /fuel/start "{}"
```

飞行中观察状态行、电量、点云。返航可选自动（探索完成/低电量）或人工 `rosservice call /fuel/return_home "{}"`。飞机到 `home_position` 悬停后自动降落，PX4 连续确认接地后**自动触发保存**，看到日志再 `Ctrl+C`：

```text
MapROS: saved occupancy map to .../occ_map.bin
MapROS: saved merged PCD to .../merged_map.pcd (N points)
```

### 第二次飞行（load）

保持定位源、坐标系、map_size、resolution 一致，在相同位置/朝向启动：

```bash
bash start_realflight.sh session:=load rviz:=true
```

确认日志已加载旧图、RViz 移动前显示旧地图，再起飞探索。返航落地后自动保存，新点追加到同一 PCD，占据图同步更新。

---

## 7. 地图复用机制与一致性约束

`session` 模式：

| 模式 | 加载旧图 | 写回 | 用途 |
| --- | --- | --- | --- |
| `fresh` | 否 | 否 | 单次运行 |
| `save` | 否 | 是 | 首次建图并保存 |
| `load` | 是 | 是 | 加载旧图续建 |

默认地图目录 `~/fuel_sim_logs`，核心文件：

| 文件 | 内容 |
| --- | --- |
| `map_prior/occ_map.bin` | FUEL 占据栅格地图 |
| `map_prior/merged_map.pcd` | 世界系累积点云 |

PCD 增量实现为**加载旧点后追加新点，不做配准、不做逐帧去重**。点数超过上限（`pcd_max_points`，默认 200 万）时自动做一次 VoxelGrid 压缩（`pcd_voxel_leaf`，默认 0.25 m）。所有写入均为 `.tmp + rename` 原子替换，加载失败直接报错、不覆盖旧文件。

**关键约束：**

- `map_size`、`resolution`、`world_frame` 两轮必须一致，否则加载报 `map dims mismatch`；
- 探索边界 `box`（黄色边框）只限制规划范围、不改变地图结构，可在两轮间调整，只要不超出 `map_size`；
- 想“先小范围、再扩大”，就让 `map_size` 两次保持足够大且不变，通过改 `box` 实现，例如：

```bash
# 第一次小范围
bash start_realflight.sh session:=save box_min_x:=-10 box_max_x:=10 box_min_y:=-10 box_max_y:=10
# 第二次扩大（map_size 不变）
bash start_realflight.sh session:=load box_min_x:=-49 box_max_x:=49 box_min_y:=-49 box_max_y:=49
```

---

## 8. 任务命令：开始 / 停止 / 返航

```bash
rosservice call /fuel/start "{}"          # 开始探索（也可点 RViz 2D Nav Goal）
rosservice call /fuel/stop "{}"           # 取消任务，原地悬停（不是返航/降落）
rosservice call /fuel/return_home "{}"    # 人工返航
```

所有返航（人工、低电量、故障、探索完成）共用降落流程：到 `home_position` 稳定后进入 HOME_HOLD，OFFBOARD 下下降到地面，连续确认接地后请求上锁，收到已上锁状态才报告 `LANDED`。低电量阈值默认 0.20。

---

## 9. 应急处理

| 情况 | 处置 |
| --- | --- |
| 定位漂移 / 点云异常 / 控制振荡 | 遥控器立即切出 OFFBOARD 接管，手动稳定降落 |
| 立即返航 | `rosservice call /fuel/return_home "{}"`，同时准备接管 |
| 取消任务但不返航 | `rosservice call /fuel/stop "{}"`，原地悬停 |
| 返航点被遮挡 | 状态显示 `OBSERVING_HOME`，自动换位观测；长时间 `FAILED` 则人工接管 |
| OFFBOARD 信号丢失 | 动作由 PX4 参数 `COM_OBL_RC_ACT` 决定，提前在地面站配置 |
| 低电量 | 自动返航，不再继续探索 |

切出 OFFBOARD 后控制器停止使用估计悬停油门；切回会先悬停并从当前位置重新规划，探索途中接管后切回仍按返航处理，不会继续探索。

---

## 10. 离线查看 PCD 点云

无需连接飞控或雷达，关闭建图节点后：

```bash
bash scripts/view_saved_pcd.sh ~/fuel_sim_logs/map_prior/merged_map.pcd map
```

点云发布到 `/saved_map/points`。第二个参数仅为 frame 标签、不做坐标变换，须与生成该 PCD 的真实坐标系一致（FUEL 用 `map`）。

---

## 11. 飞行数据记录

起飞前另开终端录制，降落后 `Ctrl+C` 停止：

```bash
source ./source.sh
bash scripts/record_flight.sh
```

默认 bag 写入 `~/flight_bags`，可用 `FLIGHT_BAG_DIR` 修改，追加话题直接加在命令后。

---

## 12. 验收标准

| 检查项 | 通过标准 |
| --- | --- |
| 起飞前链路 | MAVROS 已连接，点云有速率，里程计更新，frame 一致 |
| 首轮保存 | `occ_map.bin`、`merged_map.pcd` 存在且非空，日志确认 |
| 次轮加载 | 日志确认加载占据图与 PCD，加载点数大于 0 |
| 旧图复用 | 移动/起飞前 RViz 已显示首轮地图 |
| 坐标对齐 | 新旧点云位置合理，无整体偏移或旋转错位 |
| 增量累积 | 次轮 PCD 含首轮旧点，有新扫描时点数增加 |
| 返航降落 | 自动返航、降落、上锁正常，落地后自动保存 |
| 离线查看 | RViz 无 Fixed Frame 错误，点云位置合理 |

---

## 13. 常见问题

- **`map dims mismatch`**：两轮 map_size/resolution 不一致，恢复首轮配置或改用独立目录。
- **PCD 加载失败**：检查路径与文件是否非空；加载失败会拒绝写 PCD、不覆盖旧图，不要删旧文件。
- **新旧点云错位**：两轮定位原点、启动位置/朝向或 `world_frame` 不一致；PCD 追加不做配准。
- **没有生成 PCD**：确认点云有数据、保存信号已到达；手持测试必须手动发 `/save_occ_map`，只有真正起飞→落地才自动保存。
- **地图有机身“鬼影”**：调大 `bridge.yaml` 的 `min_range`。
- **内存/实时性不足**：`free -h` 检查，调大 `resolution` 或缩小 `map_size`。
- **需要全新地图**：指定新的 `map_prior_dir`，不要直接删除旧日志文件。

---

## 14. 参数文件位置速查

| 内容 | 文件 |
| --- | --- |
| 地图尺寸、探索边界、速度、world_frame | `src/fuel_bridge/launch/realflight.launch` |
| 多会话路径与节点装配 | `src/fuel_bridge/launch/fuel.launch` |
| 任务、返航、电量阈值 | `src/fuel_bridge/config/mission.yaml` |
| 控制器增益、悬停油门 | `src/fuel_bridge/config/uav_controller_realflight.yaml` |
| 建图、前沿、雷达视场 | `src/fuel_bridge/config/exploration.yaml` |
| 桥接数据时效、跳变保护 | `src/fuel_bridge/config/bridge.yaml` |
| 相机视野裁剪 | `src/fuel_bridge/config/view_crop.yaml` |
| 控制器状态机（起飞/降落） | `src/uav_controller/config/fsm.yaml` |
| 雷达网络 | `src/realflight_modules/faster-lio/.../MID360_config.json` |
| LIO 外参 | `src/realflight_modules/faster-lio/faster-lio/config/mid360.yaml` |
| MAVROS 串口（外部，不改） | `/opt/ros/noetic/share/mavros/launch/px4.launch` |

改 YAML/launch 后重新 `start_realflight.sh` 即可，无需编译；改 C++ 代码后需 `bash compile_fuel.sh`。软件回归测试：`bash scripts/test_fuel.sh`（合成数据，不代表实飞验收）。
