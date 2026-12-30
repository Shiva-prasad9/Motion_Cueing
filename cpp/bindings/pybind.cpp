#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "mcue/cueing.hpp"
#include "mcue/filters.hpp"
#include "mcue/platform.hpp"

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
}
