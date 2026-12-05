#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/common.sh"
bash "$simulation_dir/check_env.sh"
simulation_setup_ros
# A generated workspace keeps the simulation package and its build products
# under simulation/, while reusing the aircraft's planner/bridge/controller.
simulation_workspace="$simulation_dir/build/workspace"
mkdir -p "$simulation_workspace/src"
for simulation_source in fuel fuel_bridge messages uav_controller std_loop loop_optimization; do
  ln -sfn "$project_root/src/$simulation_source" "$simulation_workspace/src/$simulation_source"
done
ln -sfn "$simulation_package" "$simulation_workspace/src/fuel_xtdrone_sim"
catkin_make -C "$simulation_workspace" --build "$simulation_dir/build/catkin" \
  -j"${FUEL_BUILD_JOBS:-2}" -l"${FUEL_BUILD_JOBS:-2}" \
  --only-pkg-with-deps fuel_xtdrone_sim fuel_bridge std_loop loop_optimization exploration_manager plan_manage uav_controller \
  -DCATKIN_DEVEL_PREFIX="$simulation_dir/devel" \
  -DCMAKE_INSTALL_PREFIX="$simulation_dir/install" \
  -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 "$@"
