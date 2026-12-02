#pragma once
#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace diff_planner {
// Conservative check at completion of a potentially expensive sensor gate.
// Both ROS-time age and elapsed monotonic wall time must remain within limit.
inline bool maplessObservationFreshAfterVerification(
    double start_ros, double end_ros, double elapsed_wall, double max_age,
    std::initializer_list<double> stamps) {
  if (!std::isfinite(start_ros) || !std::isfinite(end_ros) || end_ros < start_ros ||
      !std::isfinite(elapsed_wall) || elapsed_wall < 0. ||
      !std::isfinite(max_age) || max_age <= 0. || stamps.size() == 0)
    return false;
  for (double stamp : stamps) {
    if (!std::isfinite(stamp) || stamp <= 0. || stamp > start_ros ||
        std::max(end_ros - stamp, start_ros - stamp + elapsed_wall) > max_age)
      return false;
  }
  return true;
}

// Local deadline guard only. This cannot establish controller receipt,
// acknowledgement, or position/velocity/acceleration continuity.
inline bool maplessLocalCommitWithinBudget(double start_ros, double end_ros,
                                          double elapsed_wall, double budget) {
  return std::isfinite(start_ros) && std::isfinite(end_ros) && end_ros >= start_ros &&
         std::isfinite(elapsed_wall) && elapsed_wall >= 0. &&
         std::isfinite(budget) && budget > 0. &&
         std::max(end_ros - start_ros, elapsed_wall) <= budget;
}
}  // namespace diff_planner
