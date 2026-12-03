#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
namespace diff_planner {
struct ExecutionYaw { double yaw{0.0}, rate{0.0}; };

inline bool useLowSpeedHeading() {
  static const bool enabled = [] {
    const char *value = std::getenv("DF_YAW_LOW_SPEED_HEADING");
    return value && value[0] == '1' && value[1] == '\0';
  }();
  return enabled;
}

// Point along horizontal motion. At a near-stationary launch use the
// imminent displacement, and at a settled end keep the previous yaw.
template <typename Trajectory>
double executionMotionYaw(const Trajectory &traj, double t, double duration, double fallback_yaw)
{
  const Eigen::Vector2d velocity = traj.getVel(t).template head<2>();
  if (useLowSpeedHeading()) {
    const double speed = velocity.norm();
    const double heading_blend = std::max(0.0, std::min(1.0, (speed - 0.30) / 0.25));
    const Eigen::Vector2d lookahead =
        (traj.getPos(std::min(duration, t + 0.8)) - traj.getPos(t)).template head<2>();
    const double stable_heading = lookahead.norm() >= 0.12
        ? std::atan2(lookahead.y(), lookahead.x()) : fallback_yaw;
    const double motion_heading = std::atan2(velocity.y(), velocity.x());
    const double error = std::remainder(motion_heading - stable_heading, 2.0 * std::acos(-1.0));
    return stable_heading + heading_blend * error;
  }
  if (velocity.norm() >= 0.06)
    return std::atan2(velocity.y(), velocity.x());
  const Eigen::Vector2d ahead =
      (traj.getPos(std::min(duration, t + 0.20)) - traj.getPos(t)).template head<2>();
  return ahead.norm() > 0.003 ? std::atan2(ahead.y(), ahead.x()) : fallback_yaw;
}

// Shared with traj_server. Do not substitute instantaneous velocity heading
// when predicting the camera/body footprint of the executed polynomial.
inline ExecutionYaw executionYawStep(ExecutionYaw state, double target, double dt) {
  if (!std::isfinite(state.yaw) || !std::isfinite(state.rate) ||
      !std::isfinite(target) || !std::isfinite(dt) || dt <= 0.)
    throw std::invalid_argument("invalid yaw execution state");
  const double pi=std::acos(-1.), vmax=2*pi, amax=5*pi;
  double delta=std::remainder(target-state.yaw,2*pi);
  const double limit=delta>=0?vmax:-vmax, acceleration=delta>=0?amax:-amax;
  double bound;
  if (std::abs(state.rate+dt*acceleration)<=vmax)
    bound=state.rate*dt+.5*acceleration*dt*dt;
  else {
    const double t1=(limit-state.rate)/acceleration;
    // Preserve the existing server's rate limiter, shared by prediction.
    bound=((dt-t1)+dt)*(limit-state.rate)/2.;
  }
  if (std::abs(delta)>std::abs(bound)) delta=bound;
  return {std::remainder(state.yaw+delta,2*pi),delta/dt};
}
// Matches fake_drone/poscmd_2_odom: acceleration determines roll/pitch.
inline Eigen::Matrix3d executionAttitude(const Eigen::Vector3d &acceleration, double yaw) {
  const Eigen::Vector3d thrust=acceleration+9.8*Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d yc(-std::sin(yaw),std::cos(yaw),0.);
  Eigen::Vector3d x=yc.cross(thrust);
  if (!acceleration.allFinite() || !std::isfinite(yaw) || x.norm()<1e-8)
    throw std::invalid_argument("singular execution attitude");
  x.normalize();Eigen::Vector3d y=thrust.cross(x);
  if(y.norm()<1e-8)throw std::invalid_argument("singular execution thrust");
  y.normalize();Eigen::Matrix3d rotation;
  rotation.col(0)=x;rotation.col(1)=y;rotation.col(2)=x.cross(y);
  return rotation;
}
}
