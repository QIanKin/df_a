#pragma once

#include <Eigen/Core>
#include <cmath>

namespace diff_planner
{
struct PanoramicRayGrid
{
  static constexpr double nominal_horizontal_deg = 79.14;
  static constexpr double nominal_vertical_deg = 63.58;

  int width, height;
  double horizontal_step, vertical_step;

  PanoramicRayGrid(double horizontal_deg, int narrow_width, int rows,
                   double vertical_deg = nominal_vertical_deg)
      : width(static_cast<int>(std::ceil(narrow_width * horizontal_deg / nominal_horizontal_deg - 1e-9))),
        height(static_cast<int>(std::ceil(rows * vertical_deg / nominal_vertical_deg - 1e-9))),
        horizontal_step(horizontal_deg * std::acos(-1.0) / (180.0 * width)),
        vertical_step(vertical_deg * std::acos(-1.0) / (180.0 * height)) {}

  Eigen::Vector2d project(const Eigen::Vector3d &point) const
  {
    const double azimuth = std::atan2(point.x(), point.z());
    const double elevation = std::atan2(point.y(), std::hypot(point.x(), point.z()));
    return {azimuth / horizontal_step + (width - 1) * 0.5,
            elevation / vertical_step + (height - 1) * 0.5};
  }

  Eigen::Vector3d direction(int x, int y) const
  {
    const double azimuth = (x - (width - 1) * 0.5) * horizontal_step;
    const double elevation = (y - (height - 1) * 0.5) * vertical_step;
    const double horizontal = std::cos(elevation);
    return {horizontal * std::sin(azimuth), std::sin(elevation), horizontal * std::cos(azimuth)};
  }

  double cellRadius(double range) const
  {
    return range * std::sqrt(0.5 * (horizontal_step * horizontal_step + vertical_step * vertical_step)) + 0.01;
  }
};
}
