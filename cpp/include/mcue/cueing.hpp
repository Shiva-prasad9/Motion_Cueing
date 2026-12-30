// Common interface for all cueing algorithms (classical washout now; adaptive washout and LQR later).
#pragma once
#include <array>

namespace mcue {

struct CueInput {              // vehicle body frame
  std::array<double, 3> f{};   // specific force (m/s^2): forward, left, up
  std::array<double, 3> w{};   // angular rate (rad/s): roll, pitch, yaw
};

struct CueCommand {            // platform pose commands
  std::array<double, 3> tripod{};   // x, y (m), yaw (rad), inertial frame
  std::array<double, 6> hexapod{};  // x, y, z (m), roll, pitch, yaw (rad), relative to the tripod
};

class CueingAlgorithm {
 public:
  virtual ~CueingAlgorithm() = default;
  virtual void reset() = 0;
  virtual CueCommand step(const CueInput& in, double dt) = 0;   // stateful, one call per sample
};

}  // namespace mcue
