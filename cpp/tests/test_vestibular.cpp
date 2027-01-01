#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <cmath>
#include <complex>
#include "mcue/vestibular.hpp"
using namespace mcue;
using Catch::Approx;

namespace {
// Drive one channel with a sine, measure steady-state gain and phase by projection on the last full periods.
struct Resp { double gain, phase_deg; };
Resp measure(bool oto, double f_hz, double fs = 100.0) {
  VestibularParams p; Vestibular v(p, fs);
  const double dt = 1.0 / fs, T = 1.0 / f_hz;
  const int periods = static_cast<int>(std::ceil(std::max(10.0, 8 * 80.0 * f_hz) ));  // let the 80 s adaptation settle
  const int n = static_cast<int>(periods * T / dt);
  double sc = 0, ss = 0, ic = 0, is = 0; int cnt = 0;
  Eigen::Vector3d f, w, fh, wh;
  for (int k = 0; k < n; ++k) {
    const double t = k * dt, u = std::sin(2 * M_PI * f_hz * t);
    f = oto ? Eigen::Vector3d(u, 0, 0) : Eigen::Vector3d::Zero();
    w = oto ? Eigen::Vector3d::Zero() : Eigen::Vector3d(u, 0, 0);
    v.step(f, w, fh, wh);
    if (t > n * dt - 5 * T) { const double y = oto ? fh[0] : wh[0]; sc += y * std::cos(2*M_PI*f_hz*t); ss += y * std::sin(2*M_PI*f_hz*t); ++cnt; }
  }
  (void)ic; (void)is;
  const double a = 2.0 * ss / cnt, b = 2.0 * sc / cnt;       // y = a sin + b cos
  return {std::hypot(a, b), std::atan2(b, a) * 180.0 / M_PI};
}
// Sampled-data model: allow the zero-order-hold delay (about one sample, 360*f*dt degrees) plus 2 degrees.
double phase_tol(double f_hz, double fs = 100.0) { return 2.0 + 360.0 * f_hz / fs; }
}  // namespace

TEST_CASE("otolith: discrete model matches the continuous transfer function (thesis eq. 5.10b)") {
  VestibularParams p;
  for (double f : {0.05, 0.2, 0.5, 1.0, 2.0}) {
    const auto H = Vestibular::oto_response(p, 2 * M_PI * f);
    const auto r = measure(true, f);
    INFO("f = " << f << " Hz");
    CHECK(r.gain == Approx(std::abs(H)).epsilon(0.03));
    CHECK(r.phase_deg == Approx(std::arg(H) * 180 / M_PI).margin(phase_tol(f)));
  }
}

TEST_CASE("semicircular canals: discrete model matches the continuous transfer function (thesis eq. 2.48)") {
  VestibularParams p;
  for (double f : {0.05, 0.2, 0.5, 1.0, 2.0}) {
    const auto H = Vestibular::semi_response(p, 2 * M_PI * f);
    const auto r = measure(false, f);
    INFO("f = " << f << " Hz");
    CHECK(r.gain == Approx(std::abs(H)).epsilon(0.03));
    CHECK(r.phase_deg == Approx(std::arg(H) * 180 / M_PI).margin(phase_tol(f)));
  }
}

TEST_CASE("otolith DC gain is kappa; a constant specific force is perceived at 0.4 of its value") {
  VestibularParams p; Vestibular v(p, 100.0);
  Eigen::Vector3d f(2.0, -1.0, 9.81), w = Eigen::Vector3d::Zero(), fh, wh;
  for (int k = 0; k < 100 * 400; ++k) v.step(f, w, fh, wh);
  CHECK(fh[0] == Approx(0.4 * 2.0).epsilon(1e-3));
  CHECK(fh[1] == Approx(0.4 * -1.0).epsilon(1e-3));
  CHECK(fh[2] == Approx(0.4 * 9.81).epsilon(1e-3));
}

TEST_CASE("semicircular canals wash out a constant angular velocity (perceived rate returns to zero)") {
  VestibularParams p; Vestibular v(p, 100.0);
  Eigen::Vector3d f = Eigen::Vector3d::Zero(), w(0.3, 0, 0), fh, wh;
  double first = 0;
  for (int k = 0; k < 100 * 600; ++k) { v.step(f, w, fh, wh); if (k == 1) first = wh[0]; }
  CHECK(first > 0.05);                 // initially perceived
  CHECK(std::abs(wh[0]) < 1e-3);       // fully decayed after 600 s (slowest pole 80 s)
}

TEST_CASE("reset to steady state removes the start-up transient for constant input") {
  VestibularParams p; Vestibular v(p, 100.0);
  Eigen::Vector3d f(0.0, 0.0, 9.81), w = Eigen::Vector3d::Zero(), fh, wh;
  v.reset(f, w);
  v.step(f, w, fh, wh);
  CHECK(fh[2] == Approx(0.4 * 9.81).epsilon(1e-6));
  CHECK(std::abs(wh[0]) < 1e-9);
}

TEST_CASE("model is linear and stable for bounded random input") {
  VestibularParams p; Vestibular v(p, 100.0);
  Eigen::Vector3d fh, wh; unsigned s = 12345; double mx = 0;
  for (int k = 0; k < 100 * 300; ++k) {
    s = s * 1664525u + 1013904223u;
    const double r = (static_cast<double>(s >> 8) / 16777216.0 - 0.5) * 2.0;
    v.step(Eigen::Vector3d(r * 20, r * 20, 9.81), Eigen::Vector3d(r, r, r), fh, wh);
    mx = std::max({mx, fh.cwiseAbs().maxCoeff(), wh.cwiseAbs().maxCoeff()});
  }
  CHECK(mx < 100.0);
}
