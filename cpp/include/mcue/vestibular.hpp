// Vestibular perception model: otolith (specific force) + semicircular canals (angular velocity).
// Source: Ellensohn, "Urban Motion Cueing Algorithms", TUM 2019 (the project's sole reference):
//   semicircular  H = tauL*tauA*s^2 / ((1+tauL*s)(1+tauA*s))          eq. 2.48 / 5.10a
//   otolith       H = kappa*(1+tauA*s) / ((1+tauL*s)(1+tauS*s))       eq. 2.52 / 5.10b
// Values as printed in eq. 5.10 (the thesis attributes them to Telban et al. [168]; not re-checked against that source).
// Perception thresholds (0.17 m/s^2, 3 deg/s) are NOT applied inside the model (thesis 5.3.2 neglects them, they are
// nonlinear); they are used to normalise errors in the metric layer.
#pragma once
#include <Eigen/Dense>

namespace mcue {

struct VestibularParams {
  // semicircular canals (thesis eq. 2.48): long and adaptation time constants [s]
  double semi_tau_long = 5.73, semi_tau_adapt = 80.0;
  // otolith (thesis eq. 5.10b)
  double oto_kappa = 0.4, oto_tau_a = 10.0, oto_tau_l = 5.0, oto_tau_s = 0.016;
};

// One second-order channel  y = (b2 s^2 + b1 s + b0)/(s^2 + a1 s + a0) u, exact zero-order-hold discretisation.
class Channel2 {
 public:
  Channel2() = default;
  Channel2(double b2, double b1, double b0, double a1, double a0, double dt);
  void reset_steady(double u0);      // start at the steady state of a constant input u0
  double step(double u);
 private:
  Eigen::Matrix2d Ad_;
  Eigen::Vector2d Bd_, C_, x_ = Eigen::Vector2d::Zero();
  double D_ = 0.0;
  Eigen::Matrix2d A_;
  Eigen::Vector2d B_;
};

class Vestibular {
 public:
  Vestibular(const VestibularParams& p, double fs_hz);
  void reset(const Eigen::Vector3d& f0, const Eigen::Vector3d& w0);
  // f: specific force [m/s^2], w: angular velocity [rad/s] (same frame). Output: perceived f (3), perceived w (3).
  void step(const Eigen::Vector3d& f, const Eigen::Vector3d& w, Eigen::Vector3d& f_hat, Eigen::Vector3d& w_hat);
  // Continuous-time frequency responses of the model (for tests / documentation)
  static std::complex<double> oto_response(const VestibularParams& p, double omega);
  static std::complex<double> semi_response(const VestibularParams& p, double omega);
 private:
  Channel2 oto_[3], semi_[3];
};

}  // namespace mcue
