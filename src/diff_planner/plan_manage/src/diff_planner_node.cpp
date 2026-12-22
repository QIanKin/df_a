// #include <ros/ros.h>
// #include <csignal>
// #include <visualization_msgs/Marker.h>

// #include <plan_manage/diff_replan_fsm.h>

// using namespace diff_planner;

// void SignalHandler(int signal) {
//   if(ros::isInitialized() && ros::isStarted() && ros::ok() && !ros::isShuttingDown()){
//     ros::shutdown();
//   }
// }

// int main(int argc, char **argv) {

//   signal(SIGINT, SignalHandler);
//   signal(SIGTERM,SignalHandler);

//   ros::init(argc, argv, "diff_planner_node", ros::init_options::NoSigintHandler);
//   ros::NodeHandle nh("~");

//   DiffReplanFSM rebo_replan;

//   rebo_replan.init(nh);

//   // ros::Duration(1.0).sleep();
//   ros::AsyncSpinner async_spinner(4);
//   async_spinner.start();
//   ros::waitForShutdown();

//   return 0;
// }

#include <ros/ros.h>
#include <visualization_msgs/Marker.h>

#include <plan_manage/diff_replan_fsm.h>

using namespace diff_planner;

int main(int argc, char **argv)
{

  ros::init(argc, argv, "diff_planner_node");
  ros::NodeHandle nh("~");

  DiffReplanFSM rebo_replan;

  rebo_replan.init(nh);

  // ros::Duration(1.0).sleep();
  ros::spin();

  return 0;
}

// ROS NodeHandle::param takes its default by reference (C++14 ODR use).
#include <plan_manage/panoramic_ray_grid.hpp>
constexpr double diff_planner::PanoramicRayGrid::nominal_horizontal_deg;
constexpr double diff_planner::PanoramicRayGrid::nominal_vertical_deg;
