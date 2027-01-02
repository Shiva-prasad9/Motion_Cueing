// Classical 9-DoF washout: tripod (x, y, yaw; low frequency) + hexapod (6 DoF; high frequency).
// Structure follows the project's reference design: frequency divider on translation into
// high / band / low paths; high -> hexapod, band -> tripod, low -> tilt coordination (hexapod roll/pitch);
// rotational washout + integration; yaw frequency divider; per-axis saturation with anti-windup.
//
// Frames and signs (right-handed): body x forward, y left, z up. Roll/pitch/yaw are rotations about x/y/z,
// so positive roll lifts the left side and positive pitch is nose DOWN. Specific force f = a - g.
#pragma once
#include <array>

#include "mcue/cueing.hpp"
#include "mcue/filters.hpp"
#include "mcue/platform.hpp"

namespace mcue {

constexpr double kGravity = 9.80665;

struct WashoutConfig {
  double fs_hz{100.0};
  // input scaling (translational: surge, sway, heave; rotational rates: roll, pitch, yaw)
  std::array<double, 3> k_f{0.5, 0.5, 0.5};
  std::array<double, 3> k_w{1.0, 1.0, 1.0};
  // soft scaling (ours): amplitude-dependent compression of the HORIZONTAL demand before the divider,
  //   r' = A*tanh(r/A) with r = |(k_f x f_x, k_f y f_y)|, direction kept. Gain 1 for small r, never above A.
  // Memoryless (no lag) but it distorts the waveform. Heave, rotation and the tilt path are not affected.
  bool soft_scaling{false};
  double soft_knee{1.85};       // A, m/s^2 of scaled demand
  // frequency divider on translation (independent filters unless `complementary`)
  int divider_order{3};
  bool complementary{false};    // band = input - low - high
  double f_low_hz{0.3};         // low-pass (tilt path) cut-off = lower edge of the tripod band
  double f_high_hz{1.5};        // high-pass (hexapod path) cut-off = upper edge of the tripod band
  double f_heave_hz{0.5};       // heave high-pass (hexapod only)
  // washout (return-to-centre high-pass) on accelerations and rates
  int washout_order{2};
  double wo_tripod_hz{0.2};
  double wo_hexapod_hz{0.5};
  double wo_rot_hz{0.3};
  // centring (ours, not in the reference design): the 2nd-order washout acts on the platform's ACTUAL state,
  //   x'' = a_in - 2 zeta wn x' - wn^2 x   (then the platform limiter),
  // so the platform returns to centre after a limit has acted. Without clipping it is the same filter as the
  // Butterworth washout when zeta = 1/sqrt(2) (up to discretisation). Covers translation and both yaw axes;
  // on yaw the washout moves behind the yaw divider (same when nothing clips) and the yaw acceleration limit
  // and braking-distance limiter apply as well. Requires washout_order 2.
  bool centring{false};
  double wo_zeta{0.70710678118654752};   // damping ratio, used only when centring
  // yaw frequency divider (low -> tripod, high -> hexapod)
  double f_yaw_hz{0.5};
  // tilt coordination has its OWN gain (applied to the raw force, independent of k_f) and a soft angle limit:
  // angle = L*tanh(raw/L) (gain 1 for small angles, smooth compression, never a hard clip).
  std::array<double, 2> k_tilt{0.05, 0.05};   // surge->pitch, sway->roll
  bool tilt_soft_limit{true};
  // tilt rate limit (rad/s). DEFAULT IS A PLACEHOLDER pending a sourced value.
  double tilt_rate_max{0.0524};       // 3 deg/s
  // share of the axis acceleration limit used by the braking-distance limiter before an end stop (ours).
  // Lower = starts braking earlier and more gently. (0, 0.9].
  double limit_brake_fraction{0.9};
  // how gradually the end-stop limiter engages (ours): time constant of its velocity control, s. The braking
  // demand then builds up over a few of these instead of switching on in one step.
  double limit_smooth_s{0.15};
  // tilt angular-acceleration limit (rad/s^2), so the tilt speed cannot change instantly (ours).
  // ASSUMED value, pending a source; 0 switches it off.
  double tilt_acc_max{0.1047};        // 6 deg/s^2
  bool tripod_enabled{true};          // false = hexapod-only baseline (no divider; hexapod takes everything above f_low)
};

struct WashoutInfo {
  std::array<bool, 9> saturated{};    // tripod x,y,yaw then hexapod x,y,z,roll,pitch,yaw
  double tilt_roll{0}, tilt_pitch{0}; // tilt-coordination part of hexapod roll/pitch (rad)
  double soft_gain{1.0};              // soft-scaling gain applied to the horizontal demand this step (1 = none)
  std::array<bool, 2> tilt_rate_limited{};  // tilt-rate (perception) limiter active: roll, pitch. NOT a platform saturation
};

class ClassicalWashout : public CueingAlgorithm {
 public:
  ClassicalWashout(const WashoutConfig& cfg, const PlatformLimits& limits);
  void reset() override;
  CueCommand step(const CueInput& in, double dt) override;
  const WashoutInfo& info() const { return info_; }
  const WashoutConfig& config() const { return cfg_; }

  static std::array<double, 2> rotate_z(double x, double y, double psi);   // rotate by +psi about z

 private:
  struct Axis {              // acceleration -> velocity -> position, with limits and anti-windup
    double v{0}, x{0};
    double brake{0.9}, smooth{0.05};
    bool step(double a, const AxisLimit& lim, double dt);   // returns true if any limit acted
    // washout about the actual state: a_in minus damping and centring feedback, then step()
    bool step_centred(double a_in, double fc_hz, double zeta, const AxisLimit& lim, double dt);
  };
  struct AngleAxis {         // rate -> angle with angle and rate limits
    double x{0};
    bool step(double rate, const AxisLimit& lim, double dt);
  };
  void set_brake();
  static double rate_limit(double prev, double target, double max_rate, double dt, bool* limited);
  struct Tilt {              // tilt angle following its target within a speed and an acceleration limit
    double x{0}, v{0}, last_target{0};
    bool step(double target, double max_rate, double max_acc, double dt);   // returns true if a limit acted
  };

  WashoutConfig cfg_;
  PlatformLimits lim_;
  // translation filters (x, y)
  Butterworth lp_[2], hp_[2], bp_hp_[2], bp_lp_[2];
  Butterworth lp_tilt_[2];                 // low-pass feeding tilt coordination (separate gain)
  Butterworth heave_hp_;
  Butterworth wo_t_[2], wo_h_[3];          // washout high-passes on accelerations
  Butterworth wo_rot_[3];                  // rotational washout on rates
  Butterworth yaw_lp_, yaw_hp_;
  Axis tri_[2], hex_[3];
  AngleAxis tri_yaw_, hex_rot_[3];
  Axis yaw_c_[2];                          // centred mode: tripod, hexapod yaw (angles mirrored into the two above)
  double yaw_in_prev_[2]{0, 0};            // previous divided yaw rate, for the acceleration input
  Tilt tilt_[2];                           // roll, pitch
  double out_roll_{0}, out_pitch_{0};
  WashoutInfo info_;
};

}  // namespace mcue
