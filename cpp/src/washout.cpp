#include "mcue/washout.hpp"

#include <algorithm>
#include <cmath>

namespace mcue {
namespace {
double clampd(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }
}  // namespace

std::array<double, 2> ClassicalWashout::rotate_z(double x, double y, double psi) {
  const double c = std::cos(psi), s = std::sin(psi);
  return {c * x - s * y, s * x + c * y};
}

bool ClassicalWashout::Axis::step(double a, const AxisLimit& lim, double dt) {
  // Keep acceleration, velocity AND position within limits without jumps in the acceleration (ours).
  // The largest speed allowed towards an end stop is the one that can still be braked to rest in the remaining
  // stroke at `brake` x the acceleration limit: sqrt(2 Ab room), turned into room / tp close to the stop so that
  // the approach ends smoothly. The acceleration is bounded by what steers the velocity to that ceiling with time
  // constant `smooth`, so the bound is continuous in position and velocity: braking builds up gradually.
  const double A = lim.acc, V = lim.vel, S = lim.stroke, Ab = brake * A;
  // tp = 4 tv is critically damped at the stop. Side effect: on a short-stroke axis the speed is held below
  // stroke / tp even at the centre (generic hexapod, tv = 0.15 s: about 0.3 m/s).
  const double tv = std::max(smooth, dt), tp = 4.0 * tv;
  const double zone = Ab * tp * tp;
  const auto ceiling = [&](double room) {
    room = std::max(room, 0.0);
    return std::min(V, room < zone ? room / tp : std::sqrt(2.0 * Ab * (room - 0.5 * zone)));
  };
  // room is judged one time constant ahead, which compensates the lag of the velocity control
  const double v_pos = ceiling(S - x - std::max(v, 0.0) * tv), v_neg = ceiling(S + x - std::max(-v, 0.0) * tv);
  const double hi = clampd((v_pos - v) / tv, -A, A), lo = clampd((-v_neg - v) / tv, -A, A);
  const double out = clampd(a, lo, hi);
  const bool guard_free = std::abs(out - a) <= 1e-9;
  bool limited = !guard_free;
  v += out * dt;
  x += v * dt;
  if (std::abs(x) > S) { x = clampd(x, -S, S); v = 0.0; limited = true; }   // last-resort guard (should not trigger)
  return limited;
}

bool ClassicalWashout::Tilt::step(double target, double max_rate, double max_acc, double dt) {
  bool limited = false;
  const double target_rate = (target - last_target) / dt;
  last_target = target;
  if (max_acc <= 0.0) {                       // speed limit only
    const double next = rate_limit(x, target, max_rate, dt, &limited);
    v = (next - x) / dt;
    x = next;
    return limited;
  }
  // wanted speed: follow the target's own speed, plus a correction that can still be braked off in time
  const double d = target - x;
  const double catch_up = std::copysign(std::min(std::abs(d) / 0.2, std::sqrt(max_acc * std::abs(d))), d);
  double want = target_rate + catch_up;
  if (std::abs(want) > max_rate) { want = std::copysign(max_rate, want); limited = true; }
  double dv = want - v;
  if (std::abs(dv) > max_acc * dt) { dv = std::copysign(max_acc * dt, dv); limited = true; }
  v += dv;
  x += v * dt;
  return limited;
}

bool ClassicalWashout::Axis::step_centred(double a_in, double fc_hz, double zeta, const AxisLimit& lim, double dt) {
  const double wn = 2.0 * std::acos(-1.0) * fc_hz;
  return step(a_in - 2.0 * zeta * wn * v - wn * wn * x, lim, dt);   // feedback is not counted as saturation
}

bool ClassicalWashout::AngleAxis::step(double rate, const AxisLimit& lim, double dt) {
  bool limited = false;
  if (std::abs(rate) > lim.vel) { rate = clampd(rate, -lim.vel, lim.vel); limited = true; }
  x += rate * dt;
  if (std::abs(x) > lim.stroke) { x = clampd(x, -lim.stroke, lim.stroke); limited = true; }
  return limited;
}

double ClassicalWashout::rate_limit(double prev, double target, double max_rate, double dt, bool* limited) {
  const double d = target - prev, m = max_rate * dt;
  if (std::abs(d) > m) { *limited = true; return prev + (d > 0 ? m : -m); }
  return target;
}

ClassicalWashout::ClassicalWashout(const WashoutConfig& c, const PlatformLimits& limits) : cfg_(c), lim_(limits) {
  if (c.f_low_hz <= 0 || c.f_high_hz <= c.f_low_hz) throw std::invalid_argument("need 0 < f_low < f_high");
  if (c.tilt_rate_max <= 0) throw std::invalid_argument("tilt rate limit must be positive");
  if (c.centring && c.washout_order != 2) throw std::invalid_argument("centring needs washout_order 2");
  if (c.centring && c.wo_zeta <= 0) throw std::invalid_argument("centring needs a positive damping ratio");
  if (c.soft_scaling && !(c.soft_knee > 0)) throw std::invalid_argument("soft scaling needs a positive knee");
  if (!(c.limit_brake_fraction > 0 && c.limit_brake_fraction <= 0.9)) throw std::invalid_argument("brake fraction must be in (0, 0.9]");
  if (!(c.limit_smooth_s > 0 && c.limit_smooth_s <= 0.5)) throw std::invalid_argument("limiter smoothing must be in (0, 0.5] s");
  if (c.tilt_acc_max < 0) throw std::invalid_argument("tilt acceleration limit cannot be negative");
  if (c.washout_order < 2) throw std::invalid_argument("washout order must be at least 2, or the platform does not return to centre");
  const double fs = c.fs_hz;
  const int n = c.divider_order, w = c.washout_order;
  const double f_hp = c.tripod_enabled ? c.f_high_hz : c.f_low_hz;   // hexapod-only: hexapod takes all above f_low
  for (int i = 0; i < 2; ++i) {
    lp_[i] = Butterworth(FilterType::LowPass, n, c.f_low_hz, fs);
    lp_tilt_[i] = Butterworth(FilterType::LowPass, n, c.f_low_hz, fs);
    hp_[i] = Butterworth(FilterType::HighPass, n, f_hp, fs);
    bp_hp_[i] = Butterworth(FilterType::HighPass, n, c.f_low_hz, fs);
    bp_lp_[i] = Butterworth(FilterType::LowPass, n, c.f_high_hz, fs);
    wo_t_[i] = Butterworth(FilterType::HighPass, w, c.wo_tripod_hz, fs);
  }
  heave_hp_ = Butterworth(FilterType::HighPass, n, c.f_heave_hz, fs);
  for (int i = 0; i < 3; ++i) {
    wo_h_[i] = Butterworth(FilterType::HighPass, w, c.wo_hexapod_hz, fs);
    wo_rot_[i] = Butterworth(FilterType::HighPass, w, c.wo_rot_hz, fs);
  }
  yaw_lp_ = Butterworth(FilterType::LowPass, n, c.f_yaw_hz, fs);
  yaw_hp_ = Butterworth(FilterType::HighPass, n, c.f_yaw_hz, fs);
  set_brake();
}

void ClassicalWashout::set_brake() {
  for (auto* a : {&tri_[0], &tri_[1], &hex_[0], &hex_[1], &hex_[2], &yaw_c_[0], &yaw_c_[1]}) { a->brake = cfg_.limit_brake_fraction; a->smooth = cfg_.limit_smooth_s; }
}

void ClassicalWashout::reset() {
  for (int i = 0; i < 2; ++i) { lp_[i].reset(); lp_tilt_[i].reset(); hp_[i].reset(); bp_hp_[i].reset(); bp_lp_[i].reset(); wo_t_[i].reset(); tri_[i] = {}; }
  heave_hp_.reset();
  for (int i = 0; i < 3; ++i) { wo_h_[i].reset(); wo_rot_[i].reset(); hex_[i] = {}; hex_rot_[i] = {}; }
  yaw_lp_.reset(); yaw_hp_.reset();
  tri_yaw_ = {};
  for (int i = 0; i < 2; ++i) { yaw_c_[i] = {}; yaw_in_prev_[i] = 0.0; }
  tilt_[0] = tilt_[1] = {};
  out_roll_ = out_pitch_ = 0.0;
  info_ = {};
  set_brake();
}

CueCommand ClassicalWashout::step(const CueInput& in, double dt) {
  info_.saturated.fill(false);
  auto& sat = info_.saturated;
  // --- scaling (heave demand = specific force minus gravity)
  double fx = cfg_.k_f[0] * in.f[0], fy = cfg_.k_f[1] * in.f[1];
  info_.soft_gain = 1.0;
  if (cfg_.soft_scaling) {
    const double r = std::hypot(fx, fy);
    if (r > 0.0) {
      const double g = cfg_.soft_knee * std::tanh(r / cfg_.soft_knee) / r;
      info_.soft_gain = g;
      fx *= g;
      fy *= g;
    }
  }
  const double az = cfg_.k_f[2] * (in.f[2] - kGravity);
  const double fxy[2] = {fx, fy};

  // --- frequency divider on surge/sway
  double low[2], band[2], high[2];
  for (int i = 0; i < 2; ++i) {
    low[i] = lp_[i].process(fxy[i]);
    high[i] = hp_[i].process(fxy[i]);
    const double b = bp_lp_[i].process(bp_hp_[i].process(fxy[i]));
    band[i] = cfg_.tripod_enabled ? (cfg_.complementary ? fxy[i] - low[i] - high[i] : b) : 0.0;
  }

  // --- yaw angles from the previous step (frames for the transformations)
  const double psi_it = tri_yaw_.x, psi_th = hex_rot_[2].x;

  // --- tripod translation: band path, rotated into the inertial frame (I R_T * T R_H)
  CueCommand out{};
  {
    const auto a = rotate_z(band[0], band[1], psi_it + psi_th);
    for (int i = 0; i < 2; ++i) {
      sat[i] = cfg_.centring ? tri_[i].step_centred(a[i], cfg_.wo_tripod_hz, cfg_.wo_zeta, lim_.tripod[i], dt)
                             : tri_[i].step(wo_t_[i].process(a[i]), lim_.tripod[i], dt);
      out.tripod[i] = tri_[i].x;
    }
  }
  // --- hexapod translation: high path rotated into the tripod frame (T R_H); heave hexapod only
  {
    const auto a = rotate_z(high[0], high[1], psi_th);
    const double acc[3] = {a[0], a[1], heave_hp_.process(az)};
    for (int i = 0; i < 3; ++i) {
      sat[3 + i] = cfg_.centring ? hex_[i].step_centred(acc[i], cfg_.wo_hexapod_hz, cfg_.wo_zeta, lim_.hexapod[i], dt)
                                 : hex_[i].step(wo_h_[i].process(acc[i]), lim_.hexapod[i], dt);
      out.hexapod[i] = hex_[i].x;
    }
  }
  // --- tilt coordination: sustained surge/sway as gravity. f_x = a_x - g sin(pitch) => pitch = -f_x/g; f_y = a_y + g sin(roll) => roll = f_y/g
  {
    bool rate_r = false, rate_p = false;
    const double tilt_low[2] = {lp_tilt_[0].process(cfg_.k_tilt[0] * in.f[0]), lp_tilt_[1].process(cfg_.k_tilt[1] * in.f[1])};
    const double roll_raw = tilt_low[1] / kGravity, pitch_raw = -tilt_low[0] / kGravity;
    const double Lr = lim_.hexapod[3].stroke, Lp = lim_.hexapod[4].stroke;
    const double roll_t = cfg_.tilt_soft_limit ? Lr * std::tanh(roll_raw / Lr) : clampd(roll_raw, -Lr, Lr);
    const double pitch_t = cfg_.tilt_soft_limit ? Lp * std::tanh(pitch_raw / Lp) : clampd(pitch_raw, -Lp, Lp);
    sat[6] = std::abs(roll_raw) > Lr;     // tilt demand beyond the angle limit is saturation (soft-compressed or clipped)
    sat[7] = std::abs(pitch_raw) > Lp;
    rate_r = tilt_[0].step(roll_t, cfg_.tilt_rate_max, cfg_.tilt_acc_max, dt);
    rate_p = tilt_[1].step(pitch_t, cfg_.tilt_rate_max, cfg_.tilt_acc_max, dt);
    info_.tilt_rate_limited = {rate_r, rate_p};
  }
  // --- rotation: scaled rates -> washout -> integrate
  const double w[3] = {cfg_.k_w[0] * in.w[0], cfg_.k_w[1] * in.w[1], cfg_.k_w[2] * in.w[2]};
  double wr[3];
  for (int i = 0; i < 3; ++i) wr[i] = wo_rot_[i].process(w[i]);
  // roll, pitch: rotational part added to tilt, total limited in angle and rate
  {
    const double ang_lim_r = lim_.hexapod[3].stroke, ang_lim_p = lim_.hexapod[4].stroke;
    for (int i = 0; i < 2; ++i) {
      const AxisLimit big{1e9, lim_.hexapod[3 + i].vel, lim_.hexapod[3 + i].acc};   // angle limit applied to the total below
      hex_rot_[i].step(wr[i], big, dt);
    }
    double roll = tilt_[0].x + hex_rot_[0].x, pitch = tilt_[1].x + hex_rot_[1].x;
    if (std::abs(roll) > ang_lim_r) { roll = clampd(roll, -ang_lim_r, ang_lim_r); sat[6] = true; }
    if (std::abs(pitch) > ang_lim_p) { pitch = clampd(pitch, -ang_lim_p, ang_lim_p); sat[7] = true; }
    // rate limit on the total command (platform angular velocity limit)
    bool lr = false, lp = false;
    out_roll_ = rate_limit(out_roll_, roll, lim_.hexapod[3].vel, dt, &lr);
    out_pitch_ = rate_limit(out_pitch_, pitch, lim_.hexapod[4].vel, dt, &lp);
    sat[6] = sat[6] || lr; sat[7] = sat[7] || lp;
    out.hexapod[3] = out_roll_; out.hexapod[4] = out_pitch_;
    info_.tilt_roll = tilt_[0].x; info_.tilt_pitch = tilt_[1].x;
  }
  // yaw: tripod low, hexapod high; hexapod-only takes all. Default: washout -> divider -> integrate.
  // Centred: divider -> washout about the actual angle (equivalent while nothing clips).
  {
    const double in_yaw = cfg_.centring ? w[2] : wr[2];
    const double lo = cfg_.tripod_enabled ? yaw_lp_.process(in_yaw) : 0.0;
    const double hp = yaw_hp_.process(in_yaw);
    const double hi = !cfg_.tripod_enabled ? in_yaw : (cfg_.complementary ? in_yaw - lo : hp);
    if (cfg_.centring) {
      const double rate[2] = {lo, hi};
      const AxisLimit* lim[2] = {&lim_.tripod[2], &lim_.hexapod[5]};
      for (int i = 0; i < 2; ++i) {
        const double acc = (rate[i] - yaw_in_prev_[i]) / dt;
        yaw_in_prev_[i] = rate[i];
        sat[i == 0 ? 2 : 8] = yaw_c_[i].step_centred(acc, cfg_.wo_rot_hz, cfg_.wo_zeta, *lim[i], dt);
      }
      tri_yaw_.x = yaw_c_[0].x;
      hex_rot_[2].x = yaw_c_[1].x;
    } else {
      sat[2] = tri_yaw_.step(lo, lim_.tripod[2], dt);
      sat[8] = hex_rot_[2].step(hi, lim_.hexapod[5], dt);
    }
    out.tripod[2] = tri_yaw_.x;
    out.hexapod[5] = hex_rot_[2].x;
  }
  return out;
}

}  // namespace mcue
