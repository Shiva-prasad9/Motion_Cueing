#include "mcue/filters.hpp"

#include <cmath>

namespace mcue {
namespace {
constexpr double kPi = 3.14159265358979323846;
}

std::complex<double> Biquad::response(double w) const {
  const std::complex<double> e1 = std::polar(1.0, -w), e2 = std::polar(1.0, -2.0 * w);
  return (b0 + b1 * e1 + b2 * e2) / (1.0 + a1 * e1 + a2 * e2);
}

bool Biquad::stable() const { return std::abs(a2) < 1.0 && std::abs(a1) < 1.0 + a2; }

Butterworth::Butterworth(FilterType type, int order, double fc, double fs) : order_(order), fs_(fs) {
  if (order < 1 || order > 4) throw std::invalid_argument("Butterworth order must be 1..4");
  if (!(fc > 0.0 && fc < 0.5 * fs)) throw std::invalid_argument("cut-off must satisfy 0 < fc < fs/2");
  const double K = std::tan(kPi * fc / fs);
  const bool hp = (type == FilterType::HighPass);
  for (int k = 0; k < order / 2; ++k) {
    const double zeta = std::sin(kPi * (2 * k + 1) / (2.0 * order));
    const double a0 = 1.0 + 2.0 * zeta * K + K * K;
    Biquad s;
    s.a1 = 2.0 * (K * K - 1.0) / a0;
    s.a2 = (1.0 - 2.0 * zeta * K + K * K) / a0;
    if (hp) { s.b0 = 1.0 / a0; s.b1 = -2.0 / a0; s.b2 = 1.0 / a0; }
    else    { s.b0 = K * K / a0; s.b1 = 2.0 * K * K / a0; s.b2 = K * K / a0; }
    sections_.push_back(s);
  }
  if (order % 2 == 1) {
    const double a0 = 1.0 + K;
    Biquad s;
    s.a1 = (K - 1.0) / a0;
    if (hp) { s.b0 = 1.0 / a0; s.b1 = -1.0 / a0; }
    else    { s.b0 = K / a0;   s.b1 = K / a0; }
    sections_.push_back(s);
  }
  if (!stable()) throw std::invalid_argument("filter design is unstable");
}

double Butterworth::process(double x) {
  for (auto& s : sections_) x = s.process(x);
  return x;
}

void Butterworth::reset() { for (auto& s : sections_) s.z1 = s.z2 = 0.0; }

std::complex<double> Butterworth::response(double f) const {
  std::complex<double> h = 1.0;
  const double w = 2.0 * kPi * f / fs_;
  for (const auto& s : sections_) h *= s.response(w);
  return h;
}

bool Butterworth::stable() const {
  for (const auto& s : sections_) if (!s.stable()) return false;
  return true;
}

}  // namespace mcue
