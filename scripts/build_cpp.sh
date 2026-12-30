#!/usr/bin/env bash
# Build the C++ core, run its tests, and install the Python module into src/mcue/.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=.venv/bin/python
cmake -S cpp -B build_cpp -DCMAKE_BUILD_TYPE=Release \
  -Dpybind11_DIR="$($PY -c 'import pybind11;print(pybind11.get_cmake_dir())')" \
  -DPython_EXECUTABLE="$(realpath $PY)" -DMCUE_PY_OUT="$(realpath src/mcue)"
cmake --build build_cpp -j4
ctest --test-dir build_cpp --output-on-failure
