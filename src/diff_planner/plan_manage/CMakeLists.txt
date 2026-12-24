cmake_minimum_required(VERSION 2.8.3)
project(diff_planner)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -Wall -g0")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  message_filters
  visualization_msgs
  rosbag
  topic_tools
  std_msgs
  geometry_msgs
  nav_msgs
  quadrotor_msgs
  sensor_msgs
  quadrotor_msgs
  plan_env
  path_searching
  traj_opt
  traj_utils
  message_generation
  cv_bridge
  pcl_conversions
)

# catkin_package(CATKIN_DEPENDS message_runtime)
catkin_package(
 INCLUDE_DIRS include
 LIBRARIES diff_planner
 CATKIN_DEPENDS plan_env path_searching traj_opt traj_utils geometry_msgs nav_msgs sensor_msgs cv_bridge pcl_conversions
#  DEPENDS system_lib
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)


add_library(guide8_manager OBJECT src/planner_manager.cpp)
target_include_directories(guide8_manager PRIVATE src/guide8)
add_dependencies(guide8_manager ${catkin_EXPORTED_TARGETS})
add_executable(diff_planner_node
  src/diff_planner_node.cpp 
  src/diff_replan_fsm.cpp
  $<TARGET_OBJECTS:guide8_manager>
  )
target_link_libraries(diff_planner_node 
  ${catkin_LIBRARIES}
  )
add_dependencies(diff_planner_node ${catkin_EXPORTED_TARGETS})

add_executable(traj_server src/traj_server.cpp)
target_link_libraries(traj_server ${catkin_LIBRARIES})
add_dependencies(traj_server ${catkin_EXPORTED_TARGETS})
# add_executable(monitor_node src/monitor_node.cpp)
# target_link_libraries(monitor_node ${catkin_LIBRARIES})


find_path(ORT_INCLUDE onnxruntime_cxx_api.h HINTS "$ENV{ONNXRUNTIME_ROOT}/include" PATH_SUFFIXES onnxruntime/core/session)
find_library(ORT_LIBRARY NAMES onnxruntime libonnxruntime.so.1 HINTS "$ENV{ONNXRUNTIME_ROOT}/lib")
if(NOT ORT_INCLUDE OR NOT ORT_LIBRARY)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT to the target's ONNX Runtime SDK")
endif()
add_library(guide8_runtime STATIC src/guide8/runtime.cpp)
target_include_directories(guide8_runtime PRIVATE ${ORT_INCLUDE})
target_compile_options(guide8_runtime PRIVATE -std=c++17 -ffp-contract=off)
target_link_libraries(guide8_runtime PUBLIC ${ORT_LIBRARY})
target_include_directories(diff_planner_node PRIVATE src/guide8)
target_link_libraries(diff_planner_node guide8_runtime)
target_include_directories(traj_server PRIVATE src/guide8)

add_executable(guide8_shadow src/guide8/shadow.cpp)
target_link_libraries(guide8_shadow guide8_runtime ${catkin_LIBRARIES})
add_dependencies(guide8_shadow ${catkin_EXPORTED_TARGETS})

add_executable(guide8_offline src/guide8/offline.cpp $<TARGET_OBJECTS:guide8_manager>)
target_link_libraries(guide8_offline guide8_runtime ${catkin_LIBRARIES})
add_dependencies(guide8_offline ${catkin_EXPORTED_TARGETS})

add_executable(guide8_field_offline src/guide8/field.cpp $<TARGET_OBJECTS:guide8_manager>)
target_link_libraries(guide8_field_offline guide8_runtime ${catkin_LIBRARIES})
add_dependencies(guide8_field_offline ${catkin_EXPORTED_TARGETS})
