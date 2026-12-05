#!/usr/bin/env bash
set -euo pipefail

simulation_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
runtime_dir="${FUEL_SIM_RUNTIME:-$simulation_dir/runtime}"
pcd_file="${1:-$runtime_dir/maps/map_prior/merged_map.pcd}"

if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [path/to/map.pcd]" >&2
  exit 2
fi
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "ROS Noetic not found at /opt/ros/noetic/setup.bash" >&2
  exit 1
fi
if [[ ! -f "$pcd_file" ]]; then
  echo "PCD file not found: $pcd_file" >&2
  echo "Usage: $0 [path/to/map.pcd]" >&2
  exit 1
fi
if [[ ! -f "$simulation_dir/devel/setup.bash" ]]; then
  echo "Simulation workspace is not built; run: bash simulation/build.sh" >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash
source "$simulation_dir/devel/setup.bash"
export ROS_HOME="${ROS_HOME:-$runtime_dir/ros}"
mkdir -p "$ROS_HOME"

exec roslaunch fuel_xtdrone_sim pcd_viewer.launch "pcd_file:=$pcd_file"
