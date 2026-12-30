#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "mcue/platform.hpp"

using namespace mcue;
using Catch::Approx;

TEST_CASE("derating scales every limit", "[platform]") {
  PlatformLimits p; p.tripod[0] = {1.0, 2.0, 4.0}; p.hexapod[2] = {0.2, 1.0, 10.0};
  const auto d = p.derated(0.75);
  CHECK(d.tripod[0].stroke == Approx(0.75)); CHECK(d.tripod[0].acc == Approx(3.0));
  CHECK(d.hexapod[2].vel == Approx(0.75)); CHECK(d.hexapod[2].acc == Approx(7.5));
}

TEST_CASE("invalid derate factors are rejected", "[platform]") {
  PlatformLimits p;
  CHECK_THROWS_AS(p.derated(0.0), std::invalid_argument);
  CHECK_THROWS_AS(p.derated(1.5), std::invalid_argument);
}

TEST_CASE("near-limit detection", "[platform]") {
  CHECK(AxisLimit::near(0.96, 1.0));
  CHECK(AxisLimit::near(-0.96, 1.0));
  CHECK_FALSE(AxisLimit::near(0.9, 1.0));
}
