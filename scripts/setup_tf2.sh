#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.android"
fetch_ros_source() {
  local name=$1 url=$2 rev=$3
  if [[ ! -d $name/.git ]]; then
    git init -q "$name"
    git -C "$name" fetch --depth 1 "$url" "$rev"
    git -C "$name" checkout -q --detach FETCH_HEAD
  fi
  test "$(git -C "$name" rev-parse HEAD)" = "$rev"
}
fetch_ros_source geometry2 https://github.com/ros2/geometry2.git f1729e6ecb35a46e7e7a0a79c2788a6078528387
fetch_ros_source console_bridge https://github.com/ros/console_bridge.git 0828d846f2d4940b4e2b5075c6c724991d0cd308
