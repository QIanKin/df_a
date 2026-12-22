#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <vector>

namespace df_plane_extra {
struct Plane {
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();
  Eigen::Vector3d base = Eigen::Vector3d::Zero();
  bool valid = false;
  bool local_shape = false;
};

inline Plane fromObservedPatch(const Eigen::Vector3d& q, const Eigen::Vector3d& side,
                              const std::vector<Eigen::Vector3d>& observed,
                              double body_half_xy_radius, double body_half_z, double clearance) {
  Plane plane;
  double nearest_sq = 1.1 * 1.1;
  const Eigen::Vector3d* hit = nullptr;
  for (const auto& p : observed) {
    const double d = (q-p).squaredNorm();
    if (d < nearest_sq) {
      nearest_sq = d;
      hit = &p;
    }
  }
  if (!hit) return plane;
  const Eigen::Vector3d side_direction = side - *hit;
  const Eigen::Vector3d seed_direction = q - *hit;
  if (side_direction.squaredNorm() < .035*.035) return plane;
  Eigen::Vector3d axis = seed_direction.squaredNorm() > .035*.035 ? seed_direction : side_direction;
  axis.normalize();
  Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  int count = 0;
  for (const auto& p : observed) {
    const Eigen::Vector3d d = p - *hit;
    if (d.squaredNorm() <= .19*.19) {
      sum += d;
      second.noalias() += d * d.transpose();
      ++count;
    }
  }
  if (count >= 6) {
    const Eigen::Vector3d mean = sum / count;
    const Eigen::Matrix3d cov = second / count - mean * mean.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> fit(cov);
    if (fit.info() == Eigen::Success && fit.eigenvalues()(2) > .00025) {
      const auto value = fit.eigenvalues();
      Eigen::Vector3d candidate = Eigen::Vector3d::Zero();
      if (value(1) >= .18*value(2) && value(0) <= .28*value(1)) {
        candidate = fit.eigenvectors().col(0);
      } else if (value(1) < .18*value(2)) {
        const Eigen::Vector3d tangent = fit.eigenvectors().col(2);
        candidate = side_direction - tangent.dot(side_direction)*tangent;
      }
      if (candidate.squaredNorm() > .0025) {
        candidate.normalize();
        if (candidate.dot(side_direction) < 0.) candidate = -candidate;
        if (candidate.dot(side_direction) >= .045 && candidate.dot(seed_direction) > -.06) {
          axis = candidate;
          plane.local_shape = true;
        }
      }
    }
  }
  if (axis.dot(side_direction) < .035) return Plane{};
  double boundary = 0.;
  for (const auto& p : observed) {
    const Eigen::Vector3d d = p - *hit;
    if (d.squaredNorm() <= .19*.19)
      boundary = std::max(boundary, std::max(0., std::min(.09, axis.dot(d))));
  }
  const double padding = body_half_xy_radius * axis.head<2>().norm()
      + body_half_z * std::abs(axis.z()) + clearance;
  plane.normal = axis;
  plane.base = *hit + (boundary+padding)*axis;
  plane.valid = true;
  return plane;
}
}
