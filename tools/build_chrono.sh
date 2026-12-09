#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "$0")/.." && pwd)"
eigen_dir="${EIGEN3_INCLUDE_DIR:-/usr/include/eigen3}"
if [[ ! -f "$eigen_dir/Eigen/Core" ]]; then
  echo 'Set EIGEN3_INCLUDE_DIR to the directory containing Eigen/Core.' >&2
  exit 1
fi
if [[ ! -f "$project_dir/external/chrono/CMakeLists.txt" ]]; then
  echo 'First clone https://github.com/projectchrono/chrono.git at tag 9.0.1 into external/chrono.' >&2
  exit 1
fi
cmake -S "$project_dir/external/chrono" -B "$project_dir/build/chrono" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$project_dir/external/chrono-install" \
  -DEIGEN3_INCLUDE_DIR="$eigen_dir" \
  -DBUILD_DEMOS=OFF -DBUILD_TESTING=OFF -DBUILD_BENCHMARKING=OFF \
  -DENABLE_MODULE_VEHICLE=OFF -DENABLE_MODULE_IRRLICHT=OFF
cmake --build "$project_dir/build/chrono" --parallel "${BUILD_JOBS:-2}"
cmake --install "$project_dir/build/chrono"
