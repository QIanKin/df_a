#pragma once

#include <limits>
#include <optimizer/poly_traj_utils.hpp>

namespace diff_planner
{
  inline bool staysWithinCenterAltitude(const poly_traj::Trajectory &trajectory, double from_t,
                                        double lower, double upper)
  {
    constexpr double tolerance = 1e-5;
    double piece_start = 0.0;
    for (const auto &piece : trajectory)
    {
      const double duration = piece.getDuration();
      if (!std::isfinite(duration) || duration <= 0.0 || !piece.getCoeffMat().allFinite())
        return false;
      const double start_in_piece = std::max(0.0, from_t - piece_start);
      piece_start += duration;
      if (start_in_piece > duration)
        continue;

      const auto altitude_valid = [&](double t) {
        const double z = piece.getPos(t).z();
        return std::isfinite(z) && lower - tolerance <= z && z <= upper + tolerance;
      };
      if (!altitude_valid(start_in_piece) || !altitude_valid(duration))
        return false;
      if (start_in_piece == duration)
        continue;

      // Endpoints alone miss dips and peaks inside a quintic piece.
      const Eigen::VectorXd vertical_velocity = piece.normalizeVelCoeffMat().row(2).transpose();
      if (!vertical_velocity.allFinite())
        return false;
      if (vertical_velocity.cwiseAbs().maxCoeff() <= std::numeric_limits<double>::epsilon())
        continue;
      const double lower_u = start_in_piece / duration;
      for (const double u : RootFinder::solvePolynomial(vertical_velocity, lower_u, 1.0, 1e-8))
        if (u > lower_u && u < 1.0 && !altitude_valid(u * duration))
          return false;
    }
    return true;
  }
}
