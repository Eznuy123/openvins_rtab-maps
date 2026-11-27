#!/usr/bin/env bash
# Build OpenVINS and the LPMS-IG1 driver. The D435 driver is already installed
# under drivers/realsense and is not compiled here.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# shellcheck disable=SC1091
set +u
source /opt/ros/jazzy/setup.bash
set -u

# D435 driver (realsense2_camera 4.58.4 + librealsense 2.58.4) is the local
# install copied into the tree. Ceres / glog / SuiteSparse for ov_init are separate.
export RS_PREFIX="${RS_PREFIX:-${ROOT}/drivers/realsense}"
export CV_PREFIX="${CV_PREFIX:-/home/yunze/.local/cvdeps/prefix/usr}"
export CMAKE_PREFIX_PATH="${CV_PREFIX}:${RS_PREFIX}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export AMENT_PREFIX_PATH="${RS_PREFIX}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}"
export LD_LIBRARY_PATH="${CV_PREFIX}/lib/x86_64-linux-gnu:${RS_PREFIX}/lib:${RS_PREFIX}/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

cd "${ROOT}"
colcon build \
  --base-paths ov_core ov_init ov_msckf ov_eval drivers/openzen_driver \
  --build-base d435_lpms/build \
  --install-base d435_lpms/install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
