#!/usr/bin/env bash
set -e

if (( $# != 0 )); then
  printf '用法：bash %s\n' "$0" >&2
  exit 2
fi

if [[ "$(uname -s)" != Linux || "$(uname -m)" != aarch64 ]]; then
  echo '请在 RK3588 机器人的 Linux 终端运行此脚本。' >&2
  exit 1
fi

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/../../.." && pwd -P)"
cd -- "$workspace"
source /opt/ros/humble/setup.bash

export MAKEFLAGS="${MAKEFLAGS:--j2}"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
exec colcon --log-base "$workspace/log" build --base-paths "$workspace/src" \
  --build-base "$workspace/build" --install-base "$workspace/install" \
  --packages-up-to hpm_system legged_real legged_deploy l0_v5_description \
    legged_mujoco mujoco luvbot_cloud_bridge set_zero \
  --parallel-workers 1 \
  --cmake-args -DLEGGED_DEPLOY_BACKEND=RKNN -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
