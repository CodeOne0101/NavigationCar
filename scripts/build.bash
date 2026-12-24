#!/usr/bin/env bash
# 在私有前缀构建 SDK，不写系统目录，也不继承其他 ROS 工作空间。
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export PATH=/usr/bin:/bin:/usr/local/bin
source /opt/ros/humble/setup.bash
export MAKEFLAGS="-j${BUILD_JOBS:-2}"
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-2}"
sdk="$PWD/build/livox-sdk"
cmake -S dependencies/Livox-SDK2 -B "$sdk" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$sdk/prefix"
cmake --build "$sdk" --target livox_lidar_sdk_static livox_lidar_sdk_shared --parallel "${BUILD_JOBS:-2}"
cmake --install "$sdk"
export CMAKE_PREFIX_PATH="$sdk/prefix:${CMAKE_PREFIX_PATH:-}"
colcon build --base-paths src dependencies --symlink-install --parallel-workers "${WORKERS:-3}" "$@" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DDISTRO_ROS=humble -Wno-dev --no-warn-unused-cli
