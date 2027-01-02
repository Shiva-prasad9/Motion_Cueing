#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "mcue/cueing.hpp"
#include "mcue/filters.hpp"
#include "mcue/platform.hpp"
#include "mcue/vestibular.hpp"
#include "mcue/washout.hpp"

namespace py = pybind11;
using namespace mcue;

PYBIND11_MODULE(_core, m) {
  m.doc() = "mcue C++ core: filters, platform limits, cueing interface";
  py::enum_<FilterType>(m, "FilterType").value("LowPass", FilterType::LowPass).value("HighPass", FilterType::HighPass);
  py::class_<Butterworth>(m, "Butterworth")
      .def(py::init<FilterType, int, double, double>(), py::arg("type"), py::arg("order"), py::arg("fc_hz"), py::arg("fs_hz"))
      .def("process", [](Butterworth& f, py::array_t<double, py::array::c_style | py::array::forcecast> x) {
        auto in = x.unchecked<1>();
        py::array_t<double> out(in.shape(0));
        auto o = out.mutable_unchecked<1>();
        for (py::ssize_t i = 0; i < in.shape(0); ++i) o(i) = f.process(in(i));
        return out;
      })
      .def("reset", &Butterworth::reset)
      .def("stable", &Butterworth::stable)
      .def("response", [](const Butterworth& f, py::array_t<double, py::array::c_style | py::array::forcecast> freqs) {
        auto in = freqs.unchecked<1>();
        py::array_t<std::complex<double>> out(in.shape(0));
        auto o = out.mutable_unchecked<1>();
        for (py::ssize_t i = 0; i < in.shape(0); ++i) o(i) = f.response(in(i));
        return out;
      });
  py::class_<AxisLimit>(m, "AxisLimit").def(py::init<double, double, double>()).def_readwrite("stroke", &AxisLimit::stroke)
      .def_readwrite("vel", &AxisLimit::vel).def_readwrite("acc", &AxisLimit::acc);
  py::class_<PlatformLimits>(m, "PlatformLimits").def(py::init<>()).def_readwrite("tripod", &PlatformLimits::tripod)
      .def_readwrite("hexapod", &PlatformLimits::hexapod).def("derated", &PlatformLimits::derated);

  py::class_<WashoutConfig>(m, "WashoutConfig").def(py::init<>())
      .def_readwrite("fs_hz", &WashoutConfig::fs_hz).def_readwrite("k_f", &WashoutConfig::k_f).def_readwrite("k_w", &WashoutConfig::k_w)
      .def_readwrite("divider_order", &WashoutConfig::divider_order).def_readwrite("complementary", &WashoutConfig::complementary)
      .def_readwrite("f_low_hz", &WashoutConfig::f_low_hz).def_readwrite("f_high_hz", &WashoutConfig::f_high_hz)
      .def_readwrite("f_heave_hz", &WashoutConfig::f_heave_hz).def_readwrite("washout_order", &WashoutConfig::washout_order)
      .def_readwrite("wo_tripod_hz", &WashoutConfig::wo_tripod_hz).def_readwrite("wo_hexapod_hz", &WashoutConfig::wo_hexapod_hz)
      .def_readwrite("wo_rot_hz", &WashoutConfig::wo_rot_hz)
      .def_readwrite("centring", &WashoutConfig::centring).def_readwrite("wo_zeta", &WashoutConfig::wo_zeta).def_readwrite("limit_brake_fraction", &WashoutConfig::limit_brake_fraction)
      .def_readwrite("soft_scaling", &WashoutConfig::soft_scaling).def_readwrite("soft_knee", &WashoutConfig::soft_knee).def_readwrite("f_yaw_hz", &WashoutConfig::f_yaw_hz)
      .def_readwrite("k_tilt", &WashoutConfig::k_tilt).def_readwrite("tilt_soft_limit", &WashoutConfig::tilt_soft_limit)
      .def_readwrite("tilt_rate_max", &WashoutConfig::tilt_rate_max)
      .def_readwrite("tilt_acc_max", &WashoutConfig::tilt_acc_max).def_readwrite("limit_smooth_s", &WashoutConfig::limit_smooth_s).def_readwrite("tripod_enabled", &WashoutConfig::tripod_enabled);

  using Arr2 = py::array_t<double, py::array::c_style | py::array::forcecast>;
  py::class_<ClassicalWashout>(m, "ClassicalWashout")
      .def(py::init<const WashoutConfig&, const PlatformLimits&>())
      .def("reset", &ClassicalWashout::reset)
      // run over a whole MotionInput: f (N,3) specific force, w (N,3) rates; returns dict of arrays
      .def("run", [](ClassicalWashout& w, Arr2 f, Arr2 r, double dt) {
        if (f.ndim() != 2 || f.shape(1) != 3 || r.ndim() != 2 || r.shape(1) != 3 || f.shape(0) != r.shape(0))
          throw std::invalid_argument("f and w must both have shape (N, 3)");
        const py::ssize_t n = f.shape(0);
        py::array_t<double> tri({n, (py::ssize_t)3}), hex({n, (py::ssize_t)6}), tilt({n, (py::ssize_t)2});
        py::array_t<double> gain(n); auto G = gain.mutable_unchecked<1>();
        py::array_t<bool> sat({n, (py::ssize_t)9}), trl({n, (py::ssize_t)2});
        auto F = f.unchecked<2>(); auto R = r.unchecked<2>();
        auto T = tri.mutable_unchecked<2>(); auto H = hex.mutable_unchecked<2>(); auto L = tilt.mutable_unchecked<2>(); auto S = sat.mutable_unchecked<2>(); auto TR = trl.mutable_unchecked<2>();
        for (py::ssize_t k = 0; k < n; ++k) {
          CueInput in; for (int j = 0; j < 3; ++j) { in.f[j] = F(k, j); in.w[j] = R(k, j); }
          const CueCommand o = w.step(in, dt);
          for (int j = 0; j < 3; ++j) T(k, j) = o.tripod[j];
          for (int j = 0; j < 6; ++j) H(k, j) = o.hexapod[j];
          L(k, 0) = w.info().tilt_roll; L(k, 1) = w.info().tilt_pitch; G(k) = w.info().soft_gain;
          for (int j = 0; j < 9; ++j) S(k, j) = w.info().saturated[j];
          TR(k, 0) = w.info().tilt_rate_limited[0]; TR(k, 1) = w.info().tilt_rate_limited[1];
        }
        py::dict d; d["tripod"] = tri; d["hexapod"] = hex; d["tilt"] = tilt; d["saturated"] = sat; d["tilt_rate_limited"] = trl; d["soft_gain"] = gain; return d;
      }, py::arg("f"), py::arg("w"), py::arg("dt"));

  py::class_<VestibularParams>(m, "VestibularParams").def(py::init<>())
      .def_readwrite("semi_tau_long", &VestibularParams::semi_tau_long).def_readwrite("semi_tau_adapt", &VestibularParams::semi_tau_adapt)
      .def_readwrite("oto_kappa", &VestibularParams::oto_kappa).def_readwrite("oto_tau_a", &VestibularParams::oto_tau_a)
      .def_readwrite("oto_tau_l", &VestibularParams::oto_tau_l).def_readwrite("oto_tau_s", &VestibularParams::oto_tau_s);
  // perceived specific force and angular velocity over a whole record; f (N,3) [m/s^2], w (N,3) [rad/s]; returns (N,6) = [f_hat, w_hat]
  m.def("vestibular_run", [](const VestibularParams& p, double fs_hz, Arr2 f, Arr2 w) {
    if (f.ndim() != 2 || f.shape(1) != 3 || w.ndim() != 2 || w.shape(1) != 3 || f.shape(0) != w.shape(0) || f.shape(0) < 1)
      throw std::invalid_argument("f and w must both have shape (N, 3), N >= 1");
    const py::ssize_t n = f.shape(0);
    Vestibular v(p, fs_hz);
    auto F = f.unchecked<2>(); auto W = w.unchecked<2>();
    v.reset(Eigen::Vector3d(F(0, 0), F(0, 1), F(0, 2)), Eigen::Vector3d(W(0, 0), W(0, 1), W(0, 2)));
    py::array_t<double> out({n, (py::ssize_t)6});
    auto O = out.mutable_unchecked<2>();
    Eigen::Vector3d fh, wh;
    for (py::ssize_t k = 0; k < n; ++k) {
      v.step(Eigen::Vector3d(F(k, 0), F(k, 1), F(k, 2)), Eigen::Vector3d(W(k, 0), W(k, 1), W(k, 2)), fh, wh);
      for (int j = 0; j < 3; ++j) { O(k, j) = fh[j]; O(k, 3 + j) = wh[j]; }
    }
    return out;
  }, py::arg("params"), py::arg("fs_hz"), py::arg("f"), py::arg("w"));
  m.def("vestibular_response", [](const VestibularParams& p, double omega) {
    return py::make_tuple(Vestibular::oto_response(p, omega), Vestibular::semi_response(p, omega));
  }, py::arg("params"), py::arg("omega_rad_s"));
}
