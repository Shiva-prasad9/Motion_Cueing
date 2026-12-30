#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <cmath>

#include "mcue/filters.hpp"

using namespace mcue;
using Catch::Approx;

TEST_CASE("low-pass has unit DC gain, high-pass has zero DC gain", "[filters]") {
  for (int n = 1; n <= 4; ++n) {
    Butterworth lp(FilterType::LowPass, n, 1.0, 100.0), hp(FilterType::HighPass, n, 1.0, 100.0);
    CHECK(std::abs(lp.response(1e-6)) == Approx(1.0).margin(1e-6));
    CHECK(std::abs(hp.response(1e-6)) == Approx(0.0).margin(1e-6));
    CHECK(std::abs(lp.response(49.0)) < 1e-3);
    CHECK(std::abs(hp.response(49.0)) == Approx(1.0).margin(1e-2));
  }
}

TEST_CASE("-3 dB at the cut-off for every order (prewarped bilinear)", "[filters]") {
  for (int n = 1; n <= 4; ++n) for (double fc : {0.05, 0.5, 2.0, 10.0}) {
    Butterworth lp(FilterType::LowPass, n, fc, 100.0), hp(FilterType::HighPass, n, fc, 100.0);
    CHECK(std::abs(lp.response(fc)) == Approx(1.0 / std::sqrt(2.0)).margin(1e-9));
    CHECK(std::abs(hp.response(fc)) == Approx(1.0 / std::sqrt(2.0)).margin(1e-9));
  }
}

TEST_CASE("high-pass step response returns to zero (washout property)", "[filters]") {
  for (int n = 1; n <= 4; ++n) {
    Butterworth hp(FilterType::HighPass, n, 0.2, 100.0);
    double y = 0;
    for (int i = 0; i < 100 * 120; ++i) y = hp.process(1.0);
    CHECK(std::abs(y) < 1e-6);
  }
}

TEST_CASE("low-pass step response settles to one", "[filters]") {
  Butterworth lp(FilterType::LowPass, 2, 0.5, 100.0);
  double y = 0;
  for (int i = 0; i < 100 * 60; ++i) y = lp.process(1.0);
  CHECK(y == Approx(1.0).margin(1e-6));
}

TEST_CASE("all designs in the intended range are stable, including very low fc/fs", "[filters]") {
  for (int n = 1; n <= 4; ++n) for (double fc : {0.01, 0.05, 0.2, 1.0, 5.0, 30.0}) for (double fs : {100.0, 1000.0}) {
    if (fc >= 0.5 * fs) continue;
    CHECK(Butterworth(FilterType::HighPass, n, fc, fs).stable());
    CHECK(Butterworth(FilterType::LowPass, n, fc, fs).stable());
  }
}

TEST_CASE("invalid designs are rejected", "[filters]") {
  CHECK_THROWS_AS(Butterworth(FilterType::LowPass, 0, 1.0, 100.0), std::invalid_argument);
  CHECK_THROWS_AS(Butterworth(FilterType::LowPass, 5, 1.0, 100.0), std::invalid_argument);
  CHECK_THROWS_AS(Butterworth(FilterType::LowPass, 2, 50.0, 100.0), std::invalid_argument);
  CHECK_THROWS_AS(Butterworth(FilterType::HighPass, 2, -1.0, 100.0), std::invalid_argument);
}

TEST_CASE("sinusoid through a filter matches the analytic response", "[filters]") {
  const double fs = 100.0, f = 0.7;
  Butterworth hp(FilterType::HighPass, 2, 0.5, fs);
  const auto H = hp.response(f);
  double peak = 0;
  for (int i = 0; i < 100 * 60; ++i) { const double y = hp.process(std::sin(2 * 3.14159265358979 * f * i / fs)); if (i > 100 * 30) peak = std::max(peak, std::abs(y)); }
  CHECK(peak == Approx(std::abs(H)).margin(1e-3));
}

TEST_CASE("independent band-pass: gain 1 mid-band, small outside", "[filters]") {
  BandPass bp(2, 0.1, 2.0, 100.0);
  CHECK(std::abs(bp.response(0.5)) > 0.85);
  CHECK(std::abs(bp.response(0.005)) < 0.01);
  CHECK(std::abs(bp.response(20.0)) < 0.01);
}

TEST_CASE("independent high+band+low does not sum to exactly one near crossovers (documented effect)", "[filters][diagnostic]") {
  const double fs = 100.0, f1 = 0.1, f2 = 2.0;
  Butterworth lp(FilterType::LowPass, 2, f1, fs), hp(FilterType::HighPass, 2, f2, fs);
  BandPass bp(2, f1, f2, fs);
  double worst = 0;
  for (double f = 0.01; f < 20.0; f *= 1.1) worst = std::max(worst, std::abs(std::abs(lp.response(f) + bp.response(f) + hp.response(f)) - 1.0));
  CHECK(worst > 0.01);   // there IS a deviation; the diagnostic in Python reports its size
}
