#!/usr/bin/env bash
# Shared paths; source from the simulation entry points.
simulation_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
project_root=$(cd -- "$simulation_dir/.." && pwd)
if [[ -f "$simulation_dir/config.local.sh" ]]; then
  source "$simulation_dir/config.local.sh"
fi
export PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
export PX4_BUILD_DIR="${PX4_BUILD_DIR:-$PX4_ROOT/build/px4_sitl_default}"
export FUEL_SIM_RUNTIME="${FUEL_SIM_RUNTIME:-$simulation_dir/runtime}"
export PX4_GAZEBO_MODELS="$PX4_ROOT/Tools/sitl_gazebo/models"
simulation_package="$simulation_dir/ros/fuel_xtdrone_sim"

simulation_setup_ros() {
  unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH LD_LIBRARY_PATH PYTHONPATH
  source /opt/ros/noetic/setup.bash
}
