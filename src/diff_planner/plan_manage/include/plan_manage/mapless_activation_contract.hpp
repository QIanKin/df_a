#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>

namespace diff_planner {

// A synchronous mapless handoff may wait only while a checked old prefix is
// available. A late candidate is rejected instead of silently changing its
// agreed head time. This deadline gate does not replace PVA/sensor checks.
inline bool maplessSwitchScheduleValid(double now, double planned_switch,
                                       double active_end, double max_wait = .5,
                                       double late_tolerance = .02) {
  return std::isfinite(now) && std::isfinite(planned_switch) &&
         std::isfinite(active_end) && std::isfinite(max_wait) &&
         std::isfinite(late_tolerance) && max_wait >= 0.0 && late_tolerance >= 0.0 &&
         now <= active_end && planned_switch <= active_end &&
         planned_switch >= now - late_tolerance && planned_switch <= now + max_wait;
}


// Predict where an active polynomial will be when a synchronous replan is
// expected to commit. The caller must still compare the candidate against the
// actual active state at commit; this prediction only improves the initial
// boundary condition and is not an activation or safety certificate.
inline bool maplessPredictedSwitchOffset(
    double now, double active_start_time, double active_duration,
    double estimated_plan_latency, double end_guard, double &offset) {
  offset = 0.0;
  if (!std::isfinite(now) || !std::isfinite(active_start_time) ||
      !std::isfinite(active_duration) || !std::isfinite(estimated_plan_latency) ||
      !std::isfinite(end_guard) || active_duration <= 0.0 ||
      estimated_plan_latency < 0.0 || end_guard < 0.0)
    return false;
  const double predicted = now + estimated_plan_latency - active_start_time;
  if (!std::isfinite(predicted) || predicted < 0.0 ||
      predicted > active_duration - end_guard)
    return false;
  offset = predicted;
  return true;
}

// Choose a time step whose first-order displacement plus a conservative
// acceleration term stays within the requested spatial sampling distance.
// The caller supplies the greater of the trajectory's measured acceleration
// and its configured acceleration bound, and also caps the returned step in
// time to limit variation between samples.
inline double maplessTrajectorySampleDt(double max_distance, double max_dt,
                                        double speed, double acceleration) {
  if (!std::isfinite(max_distance) || !std::isfinite(max_dt) ||
      !std::isfinite(speed) || !std::isfinite(acceleration) ||
      max_distance <= 0.0 || max_dt <= 0.0 || speed < 0.0 || acceleration < 0.0)
    return std::numeric_limits<double>::quiet_NaN();
  const double discriminant = speed * speed + 2.0 * acceleration * max_distance;
  if (!std::isfinite(discriminant) || discriminant < 0.0)
    return std::numeric_limits<double>::quiet_NaN();
  const double denominator = speed + std::sqrt(discriminant);
  double spatial_dt = max_dt;
  if (denominator > 1e-12)
    spatial_dt = 2.0 * max_distance / denominator;
  if (!std::isfinite(spatial_dt) || spatial_dt <= 0.0)
    return std::numeric_limits<double>::quiet_NaN();
  return std::min(max_dt, spatial_dt);
}

// Compare a candidate's initial PVA with the active polynomial evaluated at
// the intended switch time. This checks continuity between plans; it does not
// prove tracking accuracy or vehicle braking performance.
inline bool maplessPvaTransitionWithinTolerance(
    const Eigen::Vector3d &candidate_p, const Eigen::Vector3d &candidate_v,
    const Eigen::Vector3d &candidate_a, const Eigen::Vector3d &active_p,
    const Eigen::Vector3d &active_v, const Eigen::Vector3d &active_a,
    double position_tolerance, double velocity_tolerance,
    double acceleration_tolerance) {
  if (!candidate_p.allFinite() || !candidate_v.allFinite() ||
      !candidate_a.allFinite() || !active_p.allFinite() ||
      !active_v.allFinite() || !active_a.allFinite() ||
      !std::isfinite(position_tolerance) || position_tolerance < 0. ||
      !std::isfinite(velocity_tolerance) || velocity_tolerance < 0. ||
      !std::isfinite(acceleration_tolerance) || acceleration_tolerance < 0.)
    return false;
  return (candidate_p - active_p).norm() <= position_tolerance &&
         (candidate_v - active_v).norm() <= velocity_tolerance &&
         (candidate_a - active_a).norm() <= acceleration_tolerance;
}

}  // namespace diff_planner
