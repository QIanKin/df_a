#pragma once

#include <array>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace diff_planner
{
struct LearnedConstraintRequest
{
  std::array<float, 64 * 10> trajectory{};
  std::array<std::uint8_t, 64> trajectory_mask{};
  std::array<float, 5 * 512 * 3> points{};
  std::array<std::uint8_t, 5 * 512> point_mask{};
  std::array<float, 5> history_age{};
  std::array<std::uint8_t, 5> history_mask{};
};

struct LearnedConstraintRoute
{
  bool guidance_planes_v5{false};
  bool route_guidance{false};
  std::array<float, 64 * 3> state_probability{};
  std::array<float, 64 * 8 * 3> direction{};
  std::array<float, 64 * 8 * 3> anchor{};
  std::array<float, 64 * 8> slot_logits{};
  float route_probability{0.0f};
  std::array<float, 8 * 3> guide{};
};

// DFO7 bundles an ordered list of independently decoded route proposals.
constexpr std::uint32_t kMaxLearnedRoutes = 3;
struct LearnedConstraintResponse : LearnedConstraintRoute
{
  std::vector<LearnedConstraintRoute> alternate_routes;
};

using InferenceClock = std::chrono::steady_clock;

} // namespace diff_planner
