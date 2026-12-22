#include <optimizer/guide8_trace.hpp>
// dc8566bb0aaefd7550b4b5342ac2fb99d416fca04c62339b7dae8858dfa05469
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PointStamped.h>
#include <traj_utils/PolyTraj.h>
#include <traj_utils/ObservationTraj.h>
#include <optimizer/poly_traj_utils.hpp>
#include <quadrotor_msgs/PositionCommand.h>
#include <std_msgs/Empty.h>
#include <visualization_msgs/Marker.h>
#include <ros/ros.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include "shared.hpp"
// 577558cd44f37a8bed50e647f44706d495116a0cda1f5ecea632ee3e18a74e97

using namespace Eigen;

ros::Publisher pos_cmd_pub;

quadrotor_msgs::PositionCommand cmd;
// double pos_gain[3] = {0, 0, 0};
// double vel_gain[3] = {0, 0, 0};

#define FLIP_YAW_AT_END 0
#define TURN_YAW_TO_CENTER_AT_END 0

bool receive_traj_ = false;
bool emergency_hold_active_ = false;
bool emergency_hold_barrier_set_ = false;
ros::Time emergency_hold_barrier_;
ros::Time hold_yaw_stamp_;
double hold_yaw_target_ = 0.0;
double observation_look_yaw_ = std::numeric_limits<double>::quiet_NaN();
boost::shared_ptr<poly_traj::Trajectory> traj_;
double traj_duration_;
ros::Time start_time_;
int traj_id_;
ros::Time heartbeat_time_(0);
Eigen::Vector3d last_pos_ = Eigen::Vector3d::Zero();

// yaw control
double last_yaw_, last_yawdot_, slowly_flip_yaw_target_, slowly_turn_to_center_target_;
double time_forward_;
bool motion_aligned_yaw_{false};
double yaw_custom_;
bool receive_yaw_ = false;
ros::Time receive_yaw_time_(0);

void heartbeatCallback(std_msgs::EmptyPtr msg)
{
  heartbeat_time_ = ros::Time::now();
}

void emergencyHoldCallback(const geometry_msgs::PointStampedConstPtr &msg)
{
  // Trajectory and hold messages travel on separate ROS topics. A trajectory
  // published before this hold can arrive afterward; never let it restart the
  // cancelled polynomial. Use receipt time as the conservative barrier.
  const ros::Time receipt_time = ros::Time::now();
  if (!emergency_hold_barrier_set_ || receipt_time > emergency_hold_barrier_)
    emergency_hold_barrier_ = receipt_time;
  emergency_hold_barrier_set_ = true;
  const bool have_measured_position = msg && msg->header.stamp.toSec() > 0.0 &&
      std::isfinite(msg->point.x) && std::isfinite(msg->point.y) &&
      std::isfinite(msg->point.z);
  if (have_measured_position)
    last_pos_ = Eigen::Vector3d(msg->point.x, msg->point.y, msg->point.z);
  emergency_hold_active_ = true;
  receive_traj_ = false;
  observation_look_yaw_ = std::numeric_limits<double>::quiet_NaN();
  traj_id_ = 0;
  last_yawdot_ = 0.0;
  hold_yaw_stamp_ = ros::Time(0);
  ROS_ERROR("[traj_server] Mapless emergency hold latched at %s; active polynomial cancelled",
            have_measured_position ? "received position" : "last commanded position");
}

void holdYawCallback(const quadrotor_msgs::PositionCommandConstPtr &msg)
{
  const ros::Time now = ros::Time::now();
  if (!emergency_hold_active_ || !msg || !std::isfinite(msg->yaw) ||
      msg->header.stamp <= emergency_hold_barrier_ || msg->header.stamp <= hold_yaw_stamp_ ||
      msg->header.stamp > now || (now - msg->header.stamp).toSec() > 0.2)
    return;
  hold_yaw_target_ = msg->yaw;
  hold_yaw_stamp_ = msg->header.stamp;
}

void yawCallback(const quadrotor_msgs::PositionCommandPtr msg)
{
  receive_yaw_ = true;
  receive_yaw_time_ = ros::Time::now();
  yaw_custom_ = msg->yaw;
  // std::cout << "Received yaw:  " << yaw_custom_ << std::endl;
}

void acceptPolyTraj(const traj_utils::PolyTraj &trajectory, double look_yaw)
{
  diag::log("T19",trajectory.traj_id);
  const auto *msg = &trajectory;
  if (emergency_hold_barrier_set_ && msg->start_time <= emergency_hold_barrier_)
  {
    ROS_WARN_THROTTLE(1.0, "[traj_server] Rejected trajectory older than the emergency-hold barrier");
    return;
  }
  if (receive_traj_ && msg->start_time <= start_time_ &&
      (std::isfinite(look_yaw) || std::isfinite(observation_look_yaw_)))
    return;
  if (msg->order != 5)
  {
    ROS_ERROR("[traj_server] Only support trajectory order equals 5 now!");
    return;
  }
  if (msg->duration.size() * (msg->order + 1) != msg->coef_x.size())
  {
    ROS_ERROR("[traj_server] WRONG trajectory parameters, ");
    return;
  }

  int piece_nums = msg->duration.size();
  std::vector<double> dura(piece_nums);
  std::vector<poly_traj::CoefficientMat> cMats(piece_nums);
  for (int i = 0; i < piece_nums; ++i)
  {
    int i6 = i * 6;
    cMats[i].row(0) << msg->coef_x[i6 + 0], msg->coef_x[i6 + 1], msg->coef_x[i6 + 2],
        msg->coef_x[i6 + 3], msg->coef_x[i6 + 4], msg->coef_x[i6 + 5];
    cMats[i].row(1) << msg->coef_y[i6 + 0], msg->coef_y[i6 + 1], msg->coef_y[i6 + 2],
        msg->coef_y[i6 + 3], msg->coef_y[i6 + 4], msg->coef_y[i6 + 5];
    cMats[i].row(2) << msg->coef_z[i6 + 0], msg->coef_z[i6 + 1], msg->coef_z[i6 + 2],
        msg->coef_z[i6 + 3], msg->coef_z[i6 + 4], msg->coef_z[i6 + 5];

    dura[i] = msg->duration[i];
  }

  traj_.reset(new poly_traj::Trajectory(dura, cMats));

  start_time_ = msg->start_time;
  traj_duration_ = traj_->getTotalDuration();
  traj_id_ = msg->traj_id;
  observation_look_yaw_ = look_yaw;

  emergency_hold_active_ = false;
  receive_traj_ = true;
  if (std::isfinite(observation_look_yaw_))
    ROS_INFO("[traj_server] Moving observation received: trajectory_id=%d yaw=%.3f", traj_id_, observation_look_yaw_);
}

void polyTrajCallback(const traj_utils::PolyTrajConstPtr &msg)
{
  acceptPolyTraj(*msg, std::numeric_limits<double>::quiet_NaN());
}

void observationTrajCallback(const traj_utils::ObservationTrajConstPtr &msg)
{
  if (std::isfinite(msg->look_yaw))
    acceptPolyTraj(msg->trajectory, msg->look_yaw);
}

std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d &pos, double dt)
{
  constexpr double YAW_DOT_MAX_PER_SEC = 2 * M_PI;
  constexpr double YAW_DOT_DOT_MAX_PER_SEC = 5 * M_PI;
  std::pair<double, double> yaw_yawdot(0, 0);

  Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_
                            ? traj_->getPos(t_cur + time_forward_) - pos
                            : traj_->getPos(traj_duration_) - pos;
  double yaw_temp = dir.norm() > 0.1
                        ? atan2(dir(1), dir(0))
                        : last_yaw_;
  const char *yaw_source = "position_lookahead";
  if (motion_aligned_yaw_) {
    yaw_temp = diff_planner::executionMotionYaw(*traj_, t_cur, traj_duration_, last_yaw_);
    yaw_source = "motion";
  }
  if (std::isfinite(observation_look_yaw_)) {
    yaw_temp = observation_look_yaw_;
    yaw_source = "observation";
  }
  else if (receive_yaw_ && yaw_custom_ > -100.0)
  { 
    if ((ros::Time::now() - receive_yaw_time_).toSec() < 0.5)
    {
      yaw_temp = yaw_custom_;
      yaw_source = "external";
    }
    else
    {
      receive_yaw_ = false;
    }
  }

  const auto state = diff_planner::executionYawStep(
      {last_yaw_, last_yawdot_}, yaw_temp, std::max(1e-6, dt));
  static const bool trace_yaw = [] {
    const char *value = std::getenv("DF_TRACE_YAW_TARGET");
    return value && value[0] == '1' && value[1] == '\0';
  }();
  if (trace_yaw) {
    ROS_INFO_ONCE("DF_YAW_CONFIG low_speed_heading=%d low_speed_hold=%d smooth_rate=%d",
                  diff_planner::useLowSpeedHeading(), diff_planner::useLowSpeedHeadingHold(),
                  diff_planner::useSmoothYawRate());
    static ros::Time last_trace;
    static int last_trace_id = -1;
    static double last_target = 0.0;
    const ros::Time now = ros::Time::now();
    const double target_delta = std::remainder(yaw_temp - last_target, 2.0 * M_PI);
    if (traj_id_ != last_trace_id || (now - last_trace).toSec() >= 0.04 ||
        std::abs(target_delta) >= 0.35) {
      const Eigen::Vector2d velocity = traj_->getVel(t_cur).head<2>();
      const Eigen::Vector2d ahead =
          (traj_->getPos(std::min(traj_duration_, t_cur + 0.8)) - pos).head<2>();
      ROS_INFO("DF_YAW_TARGET id=%d source=%s traj_t=%.3f speed=%.3f ahead_dist=%.3f "
               "velocity_yaw=%.4f ahead_yaw=%.4f target=%.4f previous=%.4f command=%.4f "
               "previous_rate=%.4f command_rate=%.4f dt=%.4f",
               traj_id_, yaw_source, t_cur, velocity.norm(), ahead.norm(),
               std::atan2(velocity.y(), velocity.x()), std::atan2(ahead.y(), ahead.x()),
               yaw_temp, last_yaw_, state.yaw, last_yawdot_, state.rate, dt);
      last_trace = now;
      last_trace_id = traj_id_;
      last_target = yaw_temp;
    }
  }
  last_yaw_ = state.yaw;
  last_yawdot_ = state.rate;
  yaw_yawdot.first = state.yaw;
  yaw_yawdot.second = state.rate; // yaw_dot is angular rate, never target angle

  return yaw_yawdot;
}

void publish_cmd(Vector3d p, Vector3d v, Vector3d a, Vector3d j, double y, double yd)
{

  cmd.header.stamp = ros::Time::now();
  cmd.header.frame_id = "world";
  cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = traj_id_;

  cmd.position.x = p(0);
  cmd.position.y = p(1);
  cmd.position.z = p(2);
  cmd.velocity.x = v(0);
  cmd.velocity.y = v(1);
  cmd.velocity.z = v(2);
  cmd.acceleration.x = a(0);
  cmd.acceleration.y = a(1);
  cmd.acceleration.z = a(2);
  cmd.jerk.x = j(0);
  cmd.jerk.y = j(1);
  cmd.jerk.z = j(2);
  cmd.yaw = y;
  cmd.yaw_dot = yd;
  static int last132=-1;if(traj_id_>0 && last132!=traj_id_){diag::log("T20",traj_id_,cmd.header.stamp.toNSec());last132=traj_id_;}
  pos_cmd_pub.publish(cmd);

  last_pos_ = p;
}

void cmdCallback(const ros::TimerEvent &e)
{
  const double yaw_dt = e.last_real.isZero() ? 0.01 :
      std::max(1e-6, std::min(0.05, (e.current_real - e.last_real).toSec()));
  if (emergency_hold_active_)
  {
    // Keep issuing the last commanded position with zero derivatives so the
    // downstream controller does not resume the uncertified polynomial.
    const ros::Time now = ros::Time::now();
    if (!hold_yaw_stamp_.isZero() && heartbeat_time_ <= now && hold_yaw_stamp_ <= now &&
        (now - heartbeat_time_).toSec() < 0.5 && (now - hold_yaw_stamp_).toSec() < 0.2)
    {
      const auto yaw = diff_planner::executionYawStep({last_yaw_, last_yawdot_}, hold_yaw_target_, yaw_dt);
      last_yaw_ = yaw.yaw;
      last_yawdot_ = yaw.rate;
    }
    else
      last_yawdot_ = 0.0;
    publish_cmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, last_yawdot_);
    return;
  }
  /* no publishing before receive traj_ and have heartbeat */
  if (heartbeat_time_.toSec() <= 1e-5)
  {
    // ROS_ERROR_ONCE("[traj_server] No heartbeat from the planner received");
    return;
  }
  if (!receive_traj_)
    return;

  ros::Time time_now = ros::Time::now();

  if ((time_now - heartbeat_time_).toSec() > 0.5)
  {
    ROS_ERROR("[traj_server] Lost heartbeat from the planner, is it dead?");

    receive_traj_ = false;
    last_yawdot_ = 0.0;
    publish_cmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, 0);
    return;
  }

  double t_cur = (time_now - start_time_).toSec();

  Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), jer(Eigen::Vector3d::Zero());
  std::pair<double, double> yaw_yawdot(0, 0);

  // Use the control timer interval after a hold or settled endpoint. A long
  // idle gap must not become one yaw integration step on the next trajectory.
#if FLIP_YAW_AT_END or TURN_YAW_TO_CENTER_AT_END
  static bool finished = false;
#endif
  if (t_cur < traj_duration_ && t_cur >= 0.0)
  {
    pos = traj_->getPos(t_cur);
    vel = traj_->getVel(t_cur);
    acc = traj_->getAcc(t_cur);
    jer = traj_->getJer(t_cur);

    /*** calculate yaw ***/
    yaw_yawdot = calculate_yaw(t_cur, pos, yaw_dt);
    /*** calculate yaw ***/

    last_yaw_ = yaw_yawdot.first;
    last_pos_ = pos;

    slowly_flip_yaw_target_ = yaw_yawdot.first + M_PI;
    if (slowly_flip_yaw_target_ > M_PI)
      slowly_flip_yaw_target_ -= 2 * M_PI;
    if (slowly_flip_yaw_target_ < -M_PI)
      slowly_flip_yaw_target_ += 2 * M_PI;
    constexpr double CENTER[2] = {0.0, 0.0};
    slowly_turn_to_center_target_ = atan2(CENTER[1] - pos(1), CENTER[0] - pos(0));

    // publish
    publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
#if FLIP_YAW_AT_END or TURN_YAW_TO_CENTER_AT_END
    finished = false;
#endif
  }

#if FLIP_YAW_AT_END
  else if (t_cur >= traj_duration_)
  {
    if (finished)
      return;

    /* hover when finished traj_ */
    pos = traj_->getPos(traj_duration_);
    vel.setZero();
    acc.setZero();
    jer.setZero();

    if (slowly_flip_yaw_target_ > 0)
    {
      last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
      yaw_yawdot.second = M_PI / 2;
      if (last_yaw_ >= slowly_flip_yaw_target_)
      {
        finished = true;
      }
    }
    else
    {
      last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
      yaw_yawdot.second = -M_PI / 2;
      if (last_yaw_ <= slowly_flip_yaw_target_)
      {
        finished = true;
      }
    }

    yaw_yawdot.first = last_yaw_;

    publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
  }
#endif

#if TURN_YAW_TO_CENTER_AT_END
  else if (t_cur >= traj_duration_)
  {
    if (finished)
      return;

    /* hover when finished traj_ */
    pos = traj_->getPos(traj_duration_);
    vel.setZero();
    acc.setZero();
    jer.setZero();

    double d_yaw = last_yaw_ - slowly_turn_to_center_target_;
    if (d_yaw >= M_PI)
    {
      last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
      yaw_yawdot.second = M_PI / 2;
      if (last_yaw_ > M_PI)
        last_yaw_ -= 2 * M_PI;
    }
    else if (d_yaw <= -M_PI)
    {
      last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
      yaw_yawdot.second = -M_PI / 2;
      if (last_yaw_ < -M_PI)
        last_yaw_ += 2 * M_PI;
    }
    else if (d_yaw >= 0)
    {
      last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
      yaw_yawdot.second = -M_PI / 2;
      if (last_yaw_ <= slowly_turn_to_center_target_)
        finished = true;
    }
    else
    {
      last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
      yaw_yawdot.second = M_PI / 2;
      if (last_yaw_ >= slowly_turn_to_center_target_)
        finished = true;
    }

    yaw_yawdot.first = last_yaw_;

    publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
  }
#endif
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "traj_server");
  // ros::NodeHandle node;
  ros::NodeHandle nh("~");

  ros::Subscriber poly_traj_sub = nh.subscribe("planning/trajectory", 10, polyTrajCallback);
  ros::Subscriber observation_traj_sub = nh.subscribe("observation_trajectory", 1, observationTrajCallback);
  ros::Subscriber yaw_sub = nh.subscribe("/planning/yaw", 10, yawCallback);
  ros::Subscriber heartbeat_sub = nh.subscribe("heartbeat", 10, heartbeatCallback);
  ros::Subscriber emergency_hold_sub = nh.subscribe<geometry_msgs::PointStamped>("emergency_hold", 1, emergencyHoldCallback);
  ros::Subscriber hold_yaw_sub = nh.subscribe("hold_yaw", 1, holdYawCallback);
  
  pos_cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("/position_cmd", 50);

  ros::Timer cmd_timer = nh.createTimer(ros::Duration(0.01), cmdCallback);

  nh.param("traj_server/time_forward", time_forward_, -1.0);
  nh.param("traj_server/motion_aligned_yaw", motion_aligned_yaw_, false);
  ROS_INFO("P130_SERVER unified=%d",int(diff_planner::unified130()));
  last_yaw_ = 0.0;
  last_yawdot_ = 0.0;

  ros::Duration(1.0).sleep();

  ROS_INFO("[Traj server]: ready.");

  ros::spin();

  return 0;
}
