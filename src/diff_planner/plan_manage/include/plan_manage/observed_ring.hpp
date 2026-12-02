#pragma once

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace diff_planner
{
struct ObservedRing
{
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitX()};
  double half_width{0.0};
  double half_height{0.0};
  int sectors{0};
  double body_aperture_ratio_sq{std::numeric_limits<double>::infinity()};
  bool body_fits_aperture{false};
};

// Fit upright elliptical rings to first returns near a rejected trajectory.
// A fitted ring is only a guide. The caller must verify the resulting flight.
inline bool fitObservedRing(const std::vector<Eigen::Vector3d> &points,
                            const Eigen::Vector3d &witness,
                            const Eigen::Vector2d &forward,
                            double required_half_width, double required_half_height,
                            ObservedRing &ring)
{
  struct PlanePoint
  {
    double u, z, depth;
  };
  constexpr double pi = 3.14159265358979323846;
  constexpr double edge_tolerance = 0.085;
  double best_score = -std::numeric_limits<double>::infinity();
  std::minstd_rand rng(117);
  std::vector<PlanePoint> plane;
  plane.reserve(points.size());
  for (const int angle_deg : {0, -10, 10, -20, 20, -30, 30, -40, 40, -50, 50, -60, 60})
  {
    const double angle = angle_deg * pi / 180.0;
    const Eigen::Vector2d normal(std::cos(angle) * forward.x() - std::sin(angle) * forward.y(),
                                 std::sin(angle) * forward.x() + std::cos(angle) * forward.y());
    const Eigen::Vector2d lateral(-normal.y(), normal.x());
    plane.clear();
    for (const auto &point : points)
    {
      const Eigen::Vector3d offset = point - witness;
      const double depth = normal.dot(offset.head<2>());
      if (std::abs(depth) <= 0.13)
        plane.push_back({lateral.dot(offset.head<2>()), offset.z(), depth});
    }
    if (plane.size() < 18)
      continue;

    const auto coefficients = [](const PlanePoint &p) {
      return Eigen::Vector4d(p.z * p.z, p.u, p.z, 1.0);
    };
    const auto evaluate = [&](const Eigen::Vector4d &coeff, bool refine) -> Eigen::Vector4d {
      const double aspect = coeff[0];
      if (!coeff.allFinite() || aspect < 0.10 || aspect > 6.0)
        return Eigen::Vector4d::Constant(std::numeric_limits<double>::quiet_NaN()).eval();
      const double center_u = -0.5 * coeff[1], center_z = -0.5 * coeff[2] / aspect;
      const double radius_sq = center_u * center_u + aspect * center_z * center_z - coeff[3];
      if (radius_sq <= 0.0 || std::abs(center_u) > 1.1 || std::abs(center_z) > 1.3)
        return Eigen::Vector4d::Constant(std::numeric_limits<double>::quiet_NaN()).eval();
      const double width = std::sqrt(radius_sq), height = width / std::sqrt(aspect);
      if (width > 1.1 || height > 1.35)
        return Eigen::Vector4d::Constant(std::numeric_limits<double>::quiet_NaN()).eval();
      // Keep a geometrically plausible ring fit even when the body cannot
      // pass through the opening. The caller can then skip a futile approach
      // and offer an overflight/side candidate. This remains only a route
      // hypothesis; the swept-body test and live ray/hit certificate decide
      // whether passage is actually safe.
      const double body_aperture_ratio_sq =
          std::pow(required_half_width / width, 2) +
          std::pow(required_half_height / height, 2);
      const auto radial_error = [&](double u, double z) {
        const double du = (u - center_u) / width, dz = (z - center_z) / height;
        return std::abs(du * du + dz * dz - 1.0) /
            std::max(1.0, 2.0 * std::hypot(du / width, dz / height));
      };
      if (radial_error(0.0, 0.0) > 0.15)
        return Eigen::Vector4d::Constant(std::numeric_limits<double>::quiet_NaN()).eval();

      Eigen::Matrix4d gram = Eigen::Matrix4d::Zero();
      Eigen::Vector4d rhs = Eigen::Vector4d::Zero();
      std::array<bool, 12> sectors{};
      int inliers = 0, interior = 0;
      double depth_sum = 0.0, error_sum = 0.0;
      for (const auto &p : plane)
      {
        const double err = radial_error(p.u, p.z);
        const double u = (p.u - center_u) / width, z = (p.z - center_z) / height;
        if (u * u + z * z < 0.45)
          ++interior;
        if (err > edge_tolerance)
          continue;
        ++inliers;
        depth_sum += p.depth;
        error_sum += err + 0.35 * std::abs(p.depth);
        const int bin = std::min(11, static_cast<int>((std::atan2(z, u) + pi) * 6.0 / pi));
        sectors[bin] = true;
        if (refine)
        {
          const auto row = coefficients(p);
          gram.noalias() += row * row.transpose();
          rhs.noalias() -= p.u * p.u * row;
        }
      }
      const int coverage = std::count(sectors.begin(), sectors.end(), true);
      // This fit is only a route hypothesis, not a safety certificate. Keep
      // the 7-sector threshold so a partially visible real ring can still
      // propose a crossing; the full body sweep and raw point-cloud/ray
      // checks below decide whether the candidate may actually execute.
      constexpr int kMinimumRingSectors = 7;
      if (inliers < 18 || coverage < kMinimumRingSectors || interior * 3 > inliers)
        return Eigen::Vector4d::Constant(std::numeric_limits<double>::quiet_NaN()).eval();
      const double score = 5.0 * coverage + static_cast<double>(inliers) / std::sqrt(plane.size()) -
          100.0 * error_sum / inliers;
      if (score > best_score)
      {
        best_score = score;
        ring.center = witness;
        ring.center.head<2>() += center_u * lateral + depth_sum / inliers * normal;
        ring.center.z() += center_z;
        ring.normal = Eigen::Vector3d(normal.x(), normal.y(), 0.0);
        ring.half_width = width;
        ring.half_height = height;
        ring.sectors = coverage;
        ring.body_aperture_ratio_sq = body_aperture_ratio_sq;
        ring.body_fits_aperture = body_aperture_ratio_sq < 1.0;
      }
      if (refine)
      {
        Eigen::FullPivLU<Eigen::Matrix4d> decomposition(gram);
        if (decomposition.isInvertible())
          return decomposition.solve(rhs).eval();
      }
      return Eigen::Vector4d::Constant(std::numeric_limits<double>::quiet_NaN()).eval();
    };

    std::uniform_int_distribution<std::size_t> sample(0, plane.size() - 1);
    for (int attempt = 0; attempt < 80; ++attempt)
    {
      Eigen::Matrix4d mat;
      Eigen::Vector4d rhs;
      for (int i = 0; i < 4; ++i)
      {
        const auto &p = plane[sample(rng)];
        mat.row(i) = coefficients(p).transpose();
        rhs[i] = -p.u * p.u;
      }
      Eigen::FullPivLU<Eigen::Matrix4d> decomposition(mat);
      if (decomposition.isInvertible())
      {
        const auto refined = evaluate(decomposition.solve(rhs), true);
        if (refined.allFinite())
          evaluate(refined, false);
      }
    }
  }
  return std::isfinite(best_score);
}
} // namespace diff_planner
