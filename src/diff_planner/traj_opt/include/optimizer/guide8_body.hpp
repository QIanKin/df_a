#pragma once
#include <cmath>

// Assumed Alpha envelope including propeller guards. Body axes, metres.
// The pose origin is assumed at the box centre. Not a measured flight envelope.
namespace guide8_body {
constexpr double x = .550, y = .550, z = .178;
inline double radius() { return .5 * std::sqrt(x*x + y*y + z*z); }
}
