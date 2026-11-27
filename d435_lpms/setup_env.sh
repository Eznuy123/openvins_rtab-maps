#!/usr/bin/env bash
# Source this file, do not execute it:
#   source /home/yunze/open_vins/d435_lpms/setup_env.sh
#
# ROS 2 Jazzy + the D435 / LPMS-IG1 / OpenVINS workspace.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "source this file, do not run it: source ${BASH_SOURCE[0]}" >&2
  exit 1
fi

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash

export RS_PREFIX="${RS_PREFIX:-${ROOT}/drivers/realsense}"
export CV_PREFIX="${CV_PREFIX:-/home/yunze/.local/cvdeps/prefix/usr}"

# drivers/realsense holds realsense2_camera, librealsense and diagnostic_updater.
export AMENT_PREFIX_PATH="${RS_PREFIX}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}"
export CMAKE_PREFIX_PATH="${CV_PREFIX}:${RS_PREFIX}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export LD_LIBRARY_PATH="${CV_PREFIX}/lib/x86_64-linux-gnu:${RS_PREFIX}/lib:${RS_PREFIX}/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

if [[ ! -f "${ROOT}/d435_lpms/install/setup.bash" ]]; then
  echo "workspace is not built yet. Run: ${ROOT}/d435_lpms/build.sh" >&2
  return 1
fi

# shellcheck disable=SC1091
source "${ROOT}/d435_lpms/install/setup.bash"
