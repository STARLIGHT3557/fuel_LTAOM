# uav_explor 中的 MID360 / Faster-LIO 代码

## 目录与来源

完整复制自 `/home/ubt/workspace_test/src/realflight_modules/faster-lio` 的当前文件。
源仓库版本：`494cc2eccd81ee2e7f2fd541b3e1e29773ed4475`。
原目录保留不动；复制目录及其子目录不含 `.git`，统一由 uav_explor 主仓库管理。

```text
src/realflight_modules/faster-lio/
  faster-lio/          Faster-LIO 算法，ROS 包 faster_lio
  livox_ros_driver2/   MID360 雷达驱动，ROS 包 livox_ros_driver2
  ekf_pose/           EKF 与 MAVROS 位姿转发，ROS 包 ekf
  scripts/            本工程定位启动脚本
```

保留全部源码、配置、文档、第三方依赖压缩包及原有 PCD 文件。
复制时 199 个文件逐一通过 SHA-256 校验；随后适配启动脚本并补充迁移说明。
校验清单位于 `build/faster_lio_import_manifest.json`，不纳入版本管理。
原目录内的旧部署文档是历史资料，本工程的路径和构建方法以本文为准。

## 编译

在 `/home/ubt/uav_explor` 执行：

```bash
bash compile_fuel.sh
source source.sh
rospack find faster_lio
rospack find livox_ros_driver2
rospack find ekf
```

三个包应解析到本工程的 `src/realflight_modules/faster-lio`。
构建仍使用 `build/fuel` 和 `devel/fuel`，无需建立第二个工作空间。
Livox SDK2 静态库和头文件、glog、yaml-cpp、TBB、PCL 等系统依赖沿用机载电脑现有安装。

## 启动

完整系统使用 `bash start_realflight.sh`，由单个 sh 调用各模块原有入口，维护位置见 [根目录说明](../README.md#启动)。以下为单模块调试入口。

单独启动 MID360 驱动与定位：

```bash
bash src/realflight_modules/faster-lio/scripts/start_mid360.sh
# 可选 RViz
bash src/realflight_modules/faster-lio/scripts/start_mid360.sh rviz:=true
```

在已连接 MAVROS、已启动定位的环境下，按原实飞流程单独启动 EKF：

```bash
source source.sh
roslaunch ekf ekf_lidar.launch
```

启动 FUEL：

```bash
bash fuel_realflight.sh
```

FUEL 默认读取本工程的
`src/realflight_modules/faster-lio/faster-lio/config/mid360.yaml`。
仍支持通过 `lio_config:=...`、`FAST_LIO_CONFIG` 或 `FAST_LIO_ROOT` 指定其他配置。
FUEL 启动脚本继续复用已运行的 MAVROS、定位和 EKF，避免重复启动。

## 配置

复制保留雷达 IP、话题、IMU 外参、算法与 EKF 参数；未改写原工程或 PX4 参数。
MID360 网络配置位于 `livox_ros_driver2/config/MID360_config.json`。
LIO 外参与发布配置位于 `faster-lio/config/mid360.yaml`。
机体原点位移仍为原配置中的未标定占位值，本文不代表实飞验证。

## 本次集成检查

- 完整 Catkin 编译通过，退出码为 0。
- 雷达驱动、在线/离线定位和 EKF 可执行文件均已生成；加载 ROS 与本工程环境后，动态库依赖完整，无旧 workspace_test 库路径引用。
- 三个 ROS 包均解析到本工程的新目录。
- Shell 语法、launch XML、外参配置生成和三个入口的 roslaunch --nodes 配置解析通过。
- 195 个未适配文件与源目录逐字节一致；4 个适配文件仅涉及启动脚本和文档。
- 源目录与主工程原有 4 个未提交修改保持不变。
- 复制目录无独立 Git 元数据，主仓库归属已确认。
- 构建日志：build/faster_lio_import_build.log。
- 仅进行编译与配置检查，未启动任何雷达、定位、EKF 或飞行节点。

## 仿真环境接入限制

Faster-LIO / FAST-LIO 是定位与去畸变算法，不要求必须使用真实雷达硬件，
但仿真必须提供算法所需的雷达逐点时间、IMU、雷达外参和统一时钟。
仅接入普通雷达 `PointCloud2` 和 MAVROS里程计不足以启动Livox兼容的定位链。

### 当前 Gazebo 仿真实际提供的数据

- 雷达话题：`/iris_0/mid360/points`
- 雷达消息：`sensor_msgs/PointCloud2`
- 雷达点格式：仅含 `x/y/z`
- 雷达模型：10 Hz，并行光线瞬时扫描
- 位姿来源：`/iris_0/mavros/local_position/odom`
- IMU来源：`/iris_0/mavros/imu/data`

当前仿真没有启动或发布：

- Faster-LIO 的 `run_mapping_online`
- Livox 自定义雷达驱动
- `/laserMapping/cloud_registered_body`
- `/laserMapping/cloud_registered`
- `/laserMapping/odometry`
- `/laserMapping/odometry_body`

因此当前仿真中的 FUEL 不接收 Faster-LIO配准点云和 Faster-LIO里程计，
而是直接使用 MAVROS位姿和 Gazebo MID360点云。

### 缺少的关键数据

Faster-LIO的 Livox MID360 路径要求 `lidar_type: 1` 和
`livox_ros_driver/CustomMsg`。该消息需要：

- `timebase`
- `point_num`
- 每个 `CustomPoint` 的 `offset_time`
- 每个点的 `x/y/z`
- `reflectivity`
- `tag`
- `line`

Faster-LIO使用逐点 `offset_time`建立去畸变时间，
使用 Livox `tag/line`筛选有效点。

当前 Gazebo插件发布的是瞬时并行扫描，没有真实逐点扫描时间，
因此缺少：

- Livox逐点 `offset_time`
- Livox逐点 `line`
- Livox逐点 `tag`
- 与 Livox消息格式一致的雷达驱动

此外还需要：

- 雷达与 MAVROS IMU的统一仿真时间和时间同步
- MID360到IMU外参 `extrinsic_T/extrinsic_R`
- IMU到机体外参 `imu_body_T/imu_body_R`
- 足够有效点数和特征：墙面、地面或平面
- 稳定的雷达和 IMU缓存，完成 Faster-LIO初始IMU初始化

当前 Gazebo插件的瞬时并行光线与 Faster-LIO预期的逐点运动扫描不同，
普通 `PointXYZ`点云无法提供去畸变所需的逐点时间。

## 实际尝试结果

曾尝试两种仿真接入方式：

1. 发布 `livox_ros_driver/CustomMsg`
   - Livox格式可以使 Faster-LIO识别雷达类型。
   - 但仿真插件本身是瞬时并行光线，没有真实逐点扫描时间。
   - 人为补出的 `offset_time/tag/line`不能代表真实 Livox扫描。
   - 验证中仍出现 `No point, skip this scan!`。

2. 将仿真点云改成 Velodyne兼容的 `PointCloud2`
   - 格式使用 `lidar_type: 2`。
   - 仍缺少正确的逐点时间序列、环序变化和 IMU同步。
   - 验证中仍出现 `No point, skip this scan!`，
     `/laserMapping/cloud_registered_body` 和
     `/laserMapping/odometry`没有持续输出。

上述接入没有保留为仿真默认启动项，也没有修改
`/uav_exploration`实机仓库。

## 仿真接入的必要实现

要真正接入，需要在仿真端完成：

1. 修改 Gazebo MID360插件，使它按 Livox兼容格式发布逐点扫描，
   包含真实或合理模拟的 `offset_time/tag/line`。
2. 发布同步的仿真 IMU：
   `linear_acceleration`、`angular_velocity`和统一 ROS时间戳。
3. 设置并验证雷达到IMU、IMU到机体外参。
4. 启动 Faster-LIO：

```bash
roslaunch faster_lio mapping_mid360.launch
```

并确认以下话题持续输出：

```text
/laserMapping/cloud_registered_body
/laserMapping/odometry
/laserMapping/odometry_body
```

之后再把 FUEL切换为：

```text
cloud_topic:=/laserMapping/cloud_registered_body
odom_topic:=/laserMapping/odometry
```

## FAST-LIO说明

FAST-LIO 原理与Faster-LIO相同，需要雷达逐点时间、IMU、
雷达/IMU外参和统一时钟。仿真中可以接入 FAST-LIO，
但不能直接把当前瞬时 `PointXYZ`点云和 MAVROS里程计
替代算法要求的雷达逐点扫描与IMU数据。
