#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "mcue/washout.hpp"

using namespace mcue;
using Catch::Approx;

namespace {
PlatformLimits generic_limits() {     // generic placeholder limits, SI (angles in rad)
  PlatformLimits p;
  p.tripod = {AxisLimit{1.0, 1.0, 4.0}, AxisLimit{1.0, 1.0, 4.0}, AxisLimit{0.26, 1.0, 5.0}};
  p.hexapod = {AxisLimit{0.25, 1.0, 10.0}, AxisLimit{0.25, 1.0, 10.0}, AxisLimit{0.2, 1.0, 15.0},
               AxisLimit{0.26, 1.0, 17.0}, AxisLimit{0.26, 1.0, 17.0}, AxisLimit{0.26, 1.0, 17.0}};
  return p;
}
WashoutConfig unit_cfg() { WashoutConfig c; c.k_f = {1, 1, 1}; c.k_tilt = {1, 1}; c.tilt_soft_limit = false; return c; }

struct Trace { std::vector<CueCommand> out; std::vector<WashoutInfo> info; };
Trace run(ClassicalWashout& w, double T, const std::function<CueInput(double)>& gen) {
  const double dt = 1.0 / w.config().fs_hz;
  Trace tr;
  for (double t = 0; t < T; t += dt) { tr.out.push_back(w.step(gen(t), dt)); tr.info.push_back(w.info()); }
  return tr;
}
CueInput rest() { CueInput i; i.f = {0, 0, kGravity}; return i; }
}  // namespace

TEST_CASE("rest input gives zero output", "[washout]") {
  ClassicalWashout w(unit_cfg(), generic_limits());
  const auto tr = run(w, 20, [](double) { return rest(); });
  for (const auto& o : tr.out) { for (double v : o.tripod) CHECK(std::abs(v) < 1e-12); for (double v : o.hexapod) CHECK(std::abs(v) < 1e-12); }
}

TEST_CASE("sustained surge becomes pitch tilt (nose up), platform returns to centre", "[washout]") {
  ClassicalWashout w(unit_cfg(), generic_limits());
  const auto tr = run(w, 150, [](double) { auto i = rest(); i.f[0] = 2.0; return i; });
  const auto& o = tr.out.back();
  CHECK(o.hexapod[4] == Approx(-2.0 / kGravity).margin(2e-3));   // right-handed pitch: nose up is negative
  CHECK(std::abs(o.hexapod[0]) < 2e-3); CHECK(std::abs(o.tripod[0]) < 2e-3);
  CHECK(std::abs(o.hexapod[3]) < 1e-9);
}

TEST_CASE("sustained sway becomes roll tilt (right side down = positive), saturates at the angle limit", "[washout]") {
  {
    ClassicalWashout w(unit_cfg(), generic_limits());
    const auto tr = run(w, 150, [](double) { auto i = rest(); i.f[1] = 2.0; return i; });
    CHECK(tr.out.back().hexapod[3] == Approx(2.0 / kGravity).margin(2e-3));
  }
  {
    ClassicalWashout w(unit_cfg(), generic_limits());
    const auto tr = run(w, 150, [](double) { auto i = rest(); i.f[1] = 6.0; return i; });   // 6/g = 0.61 rad > 0.26 limit
    CHECK(tr.out.back().hexapod[3] == Approx(0.26).margin(1e-6));
    CHECK(tr.info.back().saturated[6]);
  }
}

TEST_CASE("tilt gain is independent of the translational gain", "[washout]") {
  auto cfg = unit_cfg(); cfg.k_f = {0.0, 0.0, 0.0}; cfg.k_tilt = {0.5, 0.5};
  ClassicalWashout w(cfg, generic_limits());
  const auto tr = run(w, 150, [](double) { auto i = rest(); i.f[0] = 2.0; return i; });
  CHECK(tr.out.back().hexapod[4] == Approx(-0.5 * 2.0 / kGravity).margin(2e-3));   // tilt follows k_tilt even with k_f = 0
}

TEST_CASE("soft tilt limit: unity gain for small angles, smooth compression, never exceeds the limit", "[washout]") {
  auto cfg = unit_cfg(); cfg.tilt_soft_limit = true; cfg.tilt_rate_max = 10.0;
  auto final_roll = [&](double fy) { ClassicalWashout w(cfg, generic_limits()); return run(w, 100, [fy](double) { auto i = rest(); i.f[1] = fy; return i; }).out.back().hexapod[3]; };
  CHECK(final_roll(0.2) == Approx(0.2 / kGravity).epsilon(0.01));            // small angle: ~linear
  const double big = final_roll(20.0), bigger = final_roll(60.0);
  CHECK(big < 0.26); CHECK(bigger <= 0.26 + 1e-12); CHECK(bigger >= big);      // monotonic, never above the limit
  CHECK(bigger > 0.99 * 0.26 * std::tanh(60.0 / kGravity / 0.26) - 1e-3);
}

TEST_CASE("short pulse displaces the platforms and both return to centre", "[washout]") {
  ClassicalWashout w(unit_cfg(), generic_limits());
  const auto tr = run(w, 90, [](double t) { auto i = rest(); if (t > 1 && t < 1.6) i.f[0] = 3.0; return i; });
  double peak_t = 0, peak_h = 0;
  for (const auto& o : tr.out) { peak_t = std::max(peak_t, std::abs(o.tripod[0])); peak_h = std::max(peak_h, std::abs(o.hexapod[0])); }
  CHECK(peak_t + peak_h > 1e-3);
  CHECK(std::abs(tr.out.back().tripod[0]) < 1e-3); CHECK(std::abs(tr.out.back().hexapod[0]) < 1e-3);
}

TEST_CASE("outputs never exceed the limits under violent input, and saturation is flagged", "[washout][property]") {
  const auto lim = generic_limits();
  ClassicalWashout w(unit_cfg(), lim);
  std::mt19937 rng(7); std::uniform_real_distribution<double> U(-50, 50);
  bool any_sat = false;
  const auto tr = run(w, 60, [&](double) { CueInput i; i.f = {U(rng), U(rng), kGravity + U(rng)}; i.w = {U(rng) * 0.1, U(rng) * 0.1, U(rng) * 0.1}; return i; });
  for (size_t k = 0; k < tr.out.size(); ++k) {
    for (int a = 0; a < 3; ++a) CHECK(std::abs(tr.out[k].tripod[a]) <= lim.tripod[a].stroke + 1e-12);
    for (int a = 0; a < 6; ++a) CHECK(std::abs(tr.out[k].hexapod[a]) <= lim.hexapod[a].stroke + 1e-12);
    for (bool s : tr.info[k].saturated) any_sat = any_sat || s;
  }
  CHECK(any_sat);
}

TEST_CASE("acceleration, velocity and position limits all hold under violent input (no end-stop impulses)", "[washout][property]") {
  const auto lim = generic_limits();
  ClassicalWashout w(unit_cfg(), lim);
  std::mt19937 rng(11); std::uniform_real_distribution<double> U(-60, 60);
  const auto tr = run(w, 90, [&](double) { CueInput i; i.f = {U(rng), U(rng), kGravity + U(rng)}; return i; });
  const double dt = 1.0 / w.config().fs_hz;
  int guard_hits = 0;
  for (size_t k = 2; k < tr.out.size(); ++k) {
    for (int a = 0; a < 3; ++a) {
      const double x0 = tr.out[k - 2].hexapod[a], x1 = tr.out[k - 1].hexapod[a], x2 = tr.out[k].hexapod[a];
      const double v1 = (x2 - x1) / dt, acc = (x2 - 2 * x1 + x0) / (dt * dt);
      CHECK(std::abs(v1) <= lim.hexapod[a].vel * 1.001 + lim.hexapod[a].acc * dt);
      if (std::abs(acc) > lim.hexapod[a].acc * 1.001) ++guard_hits;
    }
    for (int a = 0; a < 2; ++a) {
      const double x0 = tr.out[k - 2].tripod[a], x1 = tr.out[k - 1].tripod[a], x2 = tr.out[k].tripod[a];
      if (std::abs((x2 - 2 * x1 + x0) / (dt * dt)) > lim.tripod[a].acc * 1.001) ++guard_hits;
    }
  }
  CHECK(guard_hits == 0);
}

TEST_CASE("tilt rate never exceeds the limit", "[washout]") {
  auto cfg = unit_cfg(); cfg.tilt_rate_max = 0.03;
  ClassicalWashout w(cfg, generic_limits());
  const auto tr = run(w, 40, [](double t) { auto i = rest(); if (t > 2) { i.f[0] = 2.5; i.f[1] = -2.0; } return i; });
  const double dt = 1.0 / cfg.fs_hz;
  for (size_t k = 1; k < tr.info.size(); ++k) {
    CHECK(std::abs(tr.info[k].tilt_pitch - tr.info[k - 1].tilt_pitch) / dt <= cfg.tilt_rate_max + 1e-9);
    CHECK(std::abs(tr.info[k].tilt_roll - tr.info[k - 1].tilt_roll) / dt <= cfg.tilt_rate_max + 1e-9);
  }
}

TEST_CASE("tilt-rate limiting is reported separately from saturation", "[washout]") {
  ClassicalWashout w(unit_cfg(), generic_limits());
  const auto tr = run(w, 20, [](double t) { auto i = rest(); if (t > 1) i.f[0] = 2.0; return i; });   // 2 m/s^2 -> 0.2 rad, within limit
  bool rate_seen = false, sat_seen = false;
  for (const auto& in : tr.info) { rate_seen = rate_seen || in.tilt_rate_limited[1]; sat_seen = sat_seen || in.saturated[7]; }
  CHECK(rate_seen); CHECK_FALSE(sat_seen);
}

TEST_CASE("hexapod-only baseline leaves the tripod at zero", "[washout]") {
  auto cfg = unit_cfg(); cfg.tripod_enabled = false;
  ClassicalWashout w(cfg, generic_limits());
  const auto tr = run(w, 30, [](double t) { auto i = rest(); i.f[0] = 2 * std::sin(1.5 * t); i.f[1] = std::sin(0.7 * t); i.w[2] = 0.3 * std::sin(t); return i; });
  double hex = 0;
  for (const auto& o : tr.out) { for (double v : o.tripod) CHECK(v == 0.0); hex = std::max(hex, std::abs(o.hexapod[0])); }
  CHECK(hex > 1e-3);
}

TEST_CASE("mid-frequency content goes to the tripod, high frequency to the hexapod", "[washout]") {
  auto run_freq = [](double f) {
    ClassicalWashout w(unit_cfg(), generic_limits());
    const auto tr = run(w, 60, [f](double t) { auto i = rest(); i.f[0] = 1.0 * std::sin(2 * 3.14159265358979 * f * t); return i; });
    double t_pk = 0, h_pk = 0;
    for (size_t k = tr.out.size() / 2; k < tr.out.size(); ++k) { t_pk = std::max(t_pk, std::abs(tr.out[k].tripod[0])); h_pk = std::max(h_pk, std::abs(tr.out[k].hexapod[0])); }
    return std::pair<double, double>{t_pk, h_pk};
  };
  const auto mid = run_freq(0.6), hi = run_freq(6.0);
  CHECK(mid.first > mid.second);     // 0.6 Hz: tripod dominates
  CHECK(hi.second > hi.first);       // 6 Hz: hexapod dominates
}

TEST_CASE("frame rotation", "[washout]") {
  const auto r = ClassicalWashout::rotate_z(1.0, 0.0, 1.5707963267948966);
  CHECK(r[0] == Approx(0.0).margin(1e-12)); CHECK(r[1] == Approx(1.0));
}

TEST_CASE("roll-rate pulse gives a transient roll that washes out", "[washout]") {
  ClassicalWashout w(unit_cfg(), generic_limits());
  const auto tr = run(w, 80, [](double t) { auto i = rest(); if (t > 1 && t < 1.5) i.w[0] = 0.2; return i; });
  double pk = 0; for (const auto& o : tr.out) pk = std::max(pk, std::abs(o.hexapod[3]));
  CHECK(pk > 1e-3); CHECK(std::abs(tr.out.back().hexapod[3]) < 1e-3);
}

TEST_CASE("reset restores identical behaviour", "[washout]") {
  ClassicalWashout w(unit_cfg(), generic_limits());
  auto gen = [](double t) { auto i = rest(); i.f[0] = 3 * std::sin(t); i.w[2] = 0.2 * std::cos(0.5 * t); return i; };
  const auto a = run(w, 20, gen); w.reset(); const auto b = run(w, 20, gen);
  for (size_t k = 0; k < a.out.size(); ++k) for (int j = 0; j < 6; ++j) CHECK(a.out[k].hexapod[j] == b.out[k].hexapod[j]);
}

TEST_CASE("higher-order dividers and washouts stay finite and bounded", "[washout]") {
  auto cfg = unit_cfg(); cfg.divider_order = 4; cfg.washout_order = 4;
  const auto lim = generic_limits();
  ClassicalWashout w(cfg, lim);
  std::mt19937 rng(3); std::normal_distribution<double> N(0, 3);
  const auto tr = run(w, 120, [&](double) { CueInput i; i.f = {N(rng), N(rng), kGravity + N(rng)}; return i; });
  for (const auto& o : tr.out) for (int a = 0; a < 6; ++a) { CHECK(std::isfinite(o.hexapod[a])); CHECK(std::abs(o.hexapod[a]) <= lim.hexapod[a].stroke + 1e-12); }
}

TEST_CASE("invalid configuration is rejected", "[washout]") {
  auto cfg = unit_cfg(); cfg.f_low_hz = 2.0; cfg.f_high_hz = 1.0;
  CHECK_THROWS_AS(ClassicalWashout(cfg, generic_limits()), std::invalid_argument);
  cfg = unit_cfg(); cfg.tilt_rate_max = 0;
  CHECK_THROWS_AS(ClassicalWashout(cfg, generic_limits()), std::invalid_argument);
}
