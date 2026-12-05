#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/common.sh"
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "Missing ROS Noetic: /opt/ros/noetic/setup.bash" >&2
  exit 1
fi
simulation_setup_ros
export ROS_HOME="$FUEL_SIM_RUNTIME/ros"
mkdir -p "$ROS_HOME"
for simulation_command in catkin_make roslaunch rospack cmake g++ pkg-config python3; do
  command -v "$simulation_command" >/dev/null || { echo "Missing command: $simulation_command" >&2; exit 1; }
done
simulation_gazebo_version=$(pkg-config --modversion gazebo)
[[ "$simulation_gazebo_version" == 11.* ]] || { echo "Gazebo Classic 11 required; found $simulation_gazebo_version" >&2; exit 1; }
python3 -c 'import numpy, yaml, jinja2, catkin_pkg, rospkg'
for simulation_dependency in gazebo_ros mavros mavros_msgs pcl_ros cv_bridge; do
  rospack find "$simulation_dependency" >/dev/null
done
for simulation_file in "$PX4_BUILD_DIR/bin/px4" "$PX4_BUILD_DIR/etc/init.d-posix/rcS" \
  "$PX4_GAZEBO_MODELS/iris/iris.sdf.jinja" "$PX4_GAZEBO_MODELS/gps/gps.sdf"; do
  [[ -f "$simulation_file" ]] || { echo "Missing external PX4 file: $simulation_file" >&2; exit 1; }
done
for simulation_plugin in mavlink_interface multirotor_base_plugin motor_model groundtruth_plugin \
  magnetometer_plugin barometer_plugin imu_plugin gps_plugin; do
  simulation_library="$PX4_BUILD_DIR/build_gazebo/libgazebo_${simulation_plugin}.so"
  [[ -f "$simulation_library" ]] || { echo "Missing external PX4 plugin: $simulation_library" >&2; exit 1; }
done
python3 "$simulation_dir/scripts/check_resources.py" --px4-models "$PX4_GAZEBO_MODELS"
if [[ "${1:-}" == --runtime ]]; then
  for simulation_file in "$simulation_dir/devel/setup.bash" \
    "$simulation_dir/devel/lib/libfuel_mid360_gazebo.so" \
    "$simulation_dir/devel/lib/fuel_bridge/fuel_bridge" \
    "$simulation_dir/devel/lib/exploration_manager/exploration_node" \
    "$simulation_dir/devel/lib/plan_manage/traj_server" \
    "$simulation_dir/devel/lib/uav_controller/geometric_controller_node"; do
    [[ -f "$simulation_file" ]] || { echo "Missing $simulation_file; run bash simulation/build.sh" >&2; exit 1; }
  done
fi
echo "Environment OK: ROS Noetic, Gazebo $simulation_gazebo_version, external PX4 at $PX4_ROOT"
