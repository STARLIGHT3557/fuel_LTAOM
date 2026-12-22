cmake_minimum_required(VERSION 3.0.2)
project(fuel_xtdrone_sim)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs pcl_conversions)
find_package(gazebo REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
catkin_package()
include_directories(include ${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_library(fuel_mid360_gazebo SHARED src/mid360_plugin.cpp src/livox_ode_multiray_shape.cpp)
target_link_libraries(fuel_mid360_gazebo ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES} RayPlugin)
install(TARGETS fuel_mid360_gazebo LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
catkin_install_python(PROGRAMS
  scripts/prepare_simulation.py
  scripts/publish_scene_markers.py
  scripts/sim_livox_bridge.py
  scripts/lio_odom_relay.py
  scripts/dense_pcd_accumulator.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/px4_sitl.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config scan_mode DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
