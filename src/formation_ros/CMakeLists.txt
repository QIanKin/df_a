cmake_minimum_required(VERSION 3.0.2)
project(formation_ros)
find_package(catkin REQUIRED COMPONENTS rospy std_msgs std_srvs nav_msgs geometry_msgs visualization_msgs traj_utils)
catkin_package()
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../formation ${CMAKE_CURRENT_BINARY_DIR}/joint_backend)
set_target_properties(formation_planner PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_BIN_DESTINATION}")
catkin_install_python(PROGRAMS scripts/formation_demo.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
