#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/common.sh"
bash "$simulation_dir/check_env.sh" --runtime
simulation_setup_ros
mkdir -p "$FUEL_SIM_RUNTIME"
export ROS_HOME="$FUEL_SIM_RUNTIME/ros"
export FUEL_TSP_DIR="$FUEL_SIM_RUNTIME/tsp"
mkdir -p "$FUEL_TSP_DIR"
# Only this repository, external PX4 and Gazebo's installed resources are used.
# A missing mesh must fail locally instead of being downloaded or supplied by
# another workspace or the user's model cache.
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="$simulation_dir/models:$PX4_GAZEBO_MODELS:/usr/share/gazebo-11/models"
export GAZEBO_PLUGIN_PATH="$simulation_dir/devel/lib:$PX4_BUILD_DIR/build_gazebo:/opt/ros/noetic/lib"
export GAZEBO_RESOURCE_PATH="$simulation_dir:/usr/share/gazebo-11"
export LD_LIBRARY_PATH="$PX4_BUILD_DIR/build_gazebo:$LD_LIBRARY_PATH"
simulation_sensor_config="$simulation_package/config/sensor.yaml"
simulation_scene=indoor4
simulation_gui=true
simulation_rviz=true
simulation_ltaom_enabled=""
simulation_ltaom_localize=""
simulation_lio_enabled=""
simulation_ltaom_world_frame=ltaom_map
simulation_fuel_world_frame=""
simulation_odom_topic=""
simulation_session=save
simulation_max_vel=2.0
simulation_max_acc=1.0
simulation_launch_args=()
for simulation_arg in "$@"; do
  case "$simulation_arg" in
    sensor_config:=*) simulation_sensor_config="${simulation_arg#sensor_config:=}" ;;
    scene:=*) simulation_scene="${simulation_arg#scene:=}" ;;
    gui:=*) simulation_gui="${simulation_arg#gui:=}" ;;
    rviz:=*) simulation_rviz="${simulation_arg#rviz:=}" ;;
    ltaom_enabled:=*) simulation_ltaom_enabled="${simulation_arg#ltaom_enabled:=}" ;;
    ltaom_localize:=*) simulation_ltaom_localize="${simulation_arg#ltaom_localize:=}" ;;
    lio_enabled:=*) simulation_lio_enabled="${simulation_arg#lio_enabled:=}" ;;
    ltaom_world_frame:=*) simulation_ltaom_world_frame="${simulation_arg#ltaom_world_frame:=}" ;;
    fuel_world_frame:=*) simulation_fuel_world_frame="${simulation_arg#fuel_world_frame:=}" ;;
    odom_topic:=*) simulation_odom_topic="${simulation_arg#odom_topic:=}" ;;
    session:=*) simulation_session="${simulation_arg#session:=}" ;;
    max_vel:=*) simulation_max_vel="${simulation_arg#max_vel:=}" ;;
    max_acc:=*) simulation_max_acc="${simulation_arg#max_acc:=}" ;;
    *) simulation_launch_args+=("$simulation_arg") ;;
  esac
done
if [[ -z "$simulation_ltaom_enabled" ]]; then
  case "$simulation_session" in
    save|load) simulation_ltaom_enabled=true ;;
    fresh) simulation_ltaom_enabled=false ;;
  esac
fi
if [[ -z "$simulation_ltaom_localize" ]]; then
  if [[ "$simulation_ltaom_enabled" == true && "$simulation_session" == load ]]; then
    simulation_ltaom_localize=true
  else
    simulation_ltaom_localize=false
  fi
fi
if [[ "$simulation_ltaom_localize" == true &&
      ( "$simulation_ltaom_enabled" != true || "$simulation_session" != load ) ]]; then
  echo "ltaom_localize=true requires ltaom_enabled=true and session:=load" >&2
  exit 2
fi
if [[ "$simulation_lio_enabled" == true ]]; then
  # LIO 直连模式不经过 LTAOM 重定位后端；launch 内也会再次互斥。
  simulation_ltaom_enabled=false
  simulation_ltaom_localize=false
fi
if [[ -z "$simulation_fuel_world_frame" ]]; then
  if [[ "$simulation_ltaom_localize" == true ]]; then
    simulation_fuel_world_frame="$simulation_ltaom_world_frame"
  else
    simulation_fuel_world_frame=map
  fi
fi
if [[ -z "$simulation_odom_topic" ]]; then
  if [[ "$simulation_ltaom_localize" == true ]]; then
    simulation_odom_topic=/ltaom/odom_aligned
  else
    simulation_odom_topic=/iris_0/mavros/local_position/odom
  fi
fi
# 仿真工作空间提供 fuel_bridge/控制器/仿真插件；LIO 模式额外把主工作空间
# devel/fuel 作为 underlay，提供 faster_lio 与 livox_ros_driver 消息包。
if [[ "$simulation_lio_enabled" == true ]]; then
  if [[ ! -f "$project_root/devel/fuel/setup.bash" ]]; then
    echo "lio_enabled:=true 需要先在工程根目录执行 bash compile_fuel.sh（生成 faster_lio/livox_ros_driver）" >&2
    exit 2
  fi
  # shellcheck disable=SC1091
  source "$project_root/devel/fuel/setup.bash"
fi
# shellcheck disable=SC1091
source "$simulation_dir/devel/setup.bash"
if [[ "$simulation_lio_enabled" == true ]]; then
  if ! rospack find faster_lio >/dev/null 2>&1 || \
     ! rospack find livox_ros_driver >/dev/null 2>&1; then
    echo "ROS_PACKAGE_PATH 中缺少 faster_lio/livox_ros_driver，请确认 compile_fuel.sh 成功后重试" >&2
    exit 2
  fi
fi
python3 "$simulation_package/scripts/prepare_simulation.py" \
  --px4-root "$PX4_ROOT" --worlds-dir "$simulation_dir/worlds" \
  --output-dir "$FUEL_SIM_RUNTIME" --sensor-config "$simulation_sensor_config" --scene "$simulation_scene"
simulation_cloud_topic=$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["cloud_topic"])' "$FUEL_SIM_RUNTIME/inputs.yaml")
simulation_lidar_frame=$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["lidar_frame"])' "$FUEL_SIM_RUNTIME/inputs.yaml")
exec roslaunch fuel_xtdrone_sim simulation.launch runtime_dir:="$FUEL_SIM_RUNTIME" \
  scene:="$simulation_scene" cloud_topic:="$simulation_cloud_topic" lidar_frame:="$simulation_lidar_frame" \
  gui:="$simulation_gui" rviz:="$simulation_rviz" \
  lio_enabled:="${simulation_lio_enabled:-false}" \
  ltaom_enabled:="$simulation_ltaom_enabled" ltaom_localize:="$simulation_ltaom_localize" \
  ltaom_world_frame:="$simulation_ltaom_world_frame" \
  fuel_world_frame:="$simulation_fuel_world_frame" odom_topic:="$simulation_odom_topic" \
  session:="$simulation_session" \
  max_vel:="$simulation_max_vel" max_acc:="$simulation_max_acc" \
  "${simulation_launch_args[@]}"
