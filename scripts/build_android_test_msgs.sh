#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
ws=$PWD/.android/host-jazzy
export WITH_PERCEPTION=ON
source scripts/android_messages.sh host
cd "$ws"
exec env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 \
  nice -n 3 bash -ec 'source /opt/ros/jazzy/setup.bash
    exec colcon build --base-paths src --executor sequential --cmake-args -DBUILD_TESTING=OFF'
