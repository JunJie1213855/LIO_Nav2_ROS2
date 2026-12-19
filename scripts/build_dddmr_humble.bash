#!/usr/bin/env bash
set -eo pipefail
export PATH=/usr/bin:/bin:${PATH}
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/humble/setup.bash
workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${workspace_dir}"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
export MAKEFLAGS="${MAKEFLAGS:--j4}"
colcon build \
  --base-paths src/planning/global/dddmr_global_planner \
    src/planning/global/dddmr_global_python \
    src/planning/local/dddmr_local_planner \
    src/planning/exploration/dddmr_explorer \
  --build-base build_dddmr --install-base install_dddmr \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "$@"
