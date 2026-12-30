// Butterworth filter bank (orders 1-4) as cascaded biquads, bilinear transform with prewarping.
#pragma once
#include <complex>
#include <stdexcept>
#include <vector>

namespace mcue {

enum class FilterType { LowPass, HighPass };

struct Biquad {            // direct form II transposed; first-order sections use b2 = a2 = 0
  double b0{1}, b1{0}, b2{0}, a1{0}, a2{0};
  double z1{0}, z2{0};
  double process(double x) {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  std::complex<double> response(double w) const;   // w = 2*pi*f/fs (rad/sample)
  bool stable() const;                             // poles strictly inside the unit circle
};

class Butterworth {
 public:
  Butterworth() = default;
  // order in 1..4, 0 < fc < fs/2. Throws std::invalid_argument otherwise, or if the design is unstable.
  Butterworth(FilterType type, int order, double fc_hz, double fs_hz);
  double process(double x);
  void reset();
  std::complex<double> response(double f_hz) const;
  bool stable() const;
  int order() const { return order_; }
 private:
  std::vector<Biquad> sections_;
  int order_{0};
  double fs_{0};
};

// Independent band-pass = high-pass(f_lo) cascaded with low-pass(f_hi).
class BandPass {
 public:
  BandPass() = default;
  BandPass(int order, double f_lo, double f_hi, double fs) : hp_(FilterType::HighPass, order, f_lo, fs), lp_(FilterType::LowPass, order, f_hi, fs) {}
  double process(double x) { return lp_.process(hp_.process(x)); }
  void reset() { hp_.reset(); lp_.reset(); }
  std::complex<double> response(double f) const { return hp_.response(f) * lp_.response(f); }
 private:
  Butterworth hp_, lp_;
};

}  // namespace mcue
