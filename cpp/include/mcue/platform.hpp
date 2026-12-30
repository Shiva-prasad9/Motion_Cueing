// Level A platform model: per-axis limits only (no leg kinematics). Values are loaded by the caller
// (Python reads config/platform.generic.yaml or the git-ignored local file); nothing is hard-coded here.
#pragma once
#include <array>
#include <stdexcept>

namespace mcue {

struct AxisLimit {
  double stroke{0}, vel{0}, acc{0};   // symmetric limits: +-stroke, +-vel, +-acc (SI; angles in rad)
  AxisLimit derated(double f) const { return {stroke * f, vel * f, acc * f}; }
  // true if |value| is within `frac` of the limit
  static bool near(double value, double limit, double frac = 0.95) { return std::abs(value) >= frac * limit; }
};

// Axis order: tripod {x, y, yaw}; hexapod {x, y, z, roll, pitch, yaw}.
struct PlatformLimits {
  std::array<AxisLimit, 3> tripod{};
  std::array<AxisLimit, 6> hexapod{};
  PlatformLimits derated(double f) const {
    if (!(f > 0.0 && f <= 1.0)) throw std::invalid_argument("derate factor must be in (0, 1]");
    PlatformLimits o;
    for (size_t i = 0; i < 3; ++i) o.tripod[i] = tripod[i].derated(f);
    for (size_t i = 0; i < 6; ++i) o.hexapod[i] = hexapod[i].derated(f);
    return o;
  }
};

}  // namespace mcue
