#include "mcue/vestibular.hpp"
#include <complex>
#include <stdexcept>
#include <unsupported/Eigen/MatrixFunctions>

namespace mcue {

Channel2::Channel2(double b2, double b1, double b0, double a1, double a0, double dt) {
  A_ << 0, 1, -a0, -a1;
  B_ << 0, 1;
  C_ << b0 - b2 * a0, b1 - b2 * a1;
  D_ = b2;
  Eigen::Matrix3d M = Eigen::Matrix3d::Zero();   // exact ZOH via the augmented matrix exponential
  M.topLeftCorner<2, 2>() = A_ * dt;
  M.topRightCorner<2, 1>() = B_ * dt;
  const Eigen::Matrix3d E = M.exp();
  Ad_ = E.topLeftCorner<2, 2>();
  Bd_ = E.topRightCorner<2, 1>();
}

void Channel2::reset_steady(double u0) { x_ = -A_.inverse() * B_ * u0; }

double Channel2::step(double u) {
  const double y = C_.dot(x_) + D_ * u;   // output before the state update (y[k] uses x[k], u[k])
  x_ = Ad_ * x_ + Bd_ * u;
  return y;
}

Vestibular::Vestibular(const VestibularParams& p, double fs_hz) {
  if (fs_hz <= 0) throw std::invalid_argument("fs_hz must be positive");
  const double dt = 1.0 / fs_hz;
  // semicircular: s^2/(s^2 + a1 s + a0), a1 = (tL+tA)/(tL tA), a0 = 1/(tL tA)
  const double tl = p.semi_tau_long, ta = p.semi_tau_adapt;
  for (auto& c : semi_) c = Channel2(1.0, 0.0, 0.0, (tl + ta) / (tl * ta), 1.0 / (tl * ta), dt);
  // otolith: kappa/(tL tS) (1 + tA s) / (s^2 + a1 s + a0)
  const double ol = p.oto_tau_l, os = p.oto_tau_s;
  const double g = p.oto_kappa / (ol * os);
  for (auto& c : oto_) c = Channel2(0.0, g * p.oto_tau_a, g, (ol + os) / (ol * os), 1.0 / (ol * os), dt);
}

void Vestibular::reset(const Eigen::Vector3d& f0, const Eigen::Vector3d& w0) {
  for (int i = 0; i < 3; ++i) { oto_[i].reset_steady(f0[i]); semi_[i].reset_steady(w0[i]); }
}

void Vestibular::step(const Eigen::Vector3d& f, const Eigen::Vector3d& w, Eigen::Vector3d& f_hat, Eigen::Vector3d& w_hat) {
  for (int i = 0; i < 3; ++i) { f_hat[i] = oto_[i].step(f[i]); w_hat[i] = semi_[i].step(w[i]); }
}

std::complex<double> Vestibular::oto_response(const VestibularParams& p, double omega) {
  const std::complex<double> s(0.0, omega);
  return p.oto_kappa * (1.0 + p.oto_tau_a * s) / ((1.0 + p.oto_tau_l * s) * (1.0 + p.oto_tau_s * s));
}
std::complex<double> Vestibular::semi_response(const VestibularParams& p, double omega) {
  const std::complex<double> s(0.0, omega);
  return p.semi_tau_long * p.semi_tau_adapt * s * s / ((1.0 + p.semi_tau_long * s) * (1.0 + p.semi_tau_adapt * s));
}

}  // namespace mcue
