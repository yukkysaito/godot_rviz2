#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
if [[ ${1:-} != --arch || ! ${2:-} =~ ^(x86_64|arm64-v8a|linux)$ ]]; then
  echo "usage: $0 --arch x86_64|arm64-v8a|linux" >&2
  exit 2
fi
mkdir -p "$out/docker" "$out/$2"
msgs=${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_msgs
test -d "$msgs"
extra=()
if [[ $2 != linux ]]; then
  scripts/setup_tf2.sh
  ws=$out/ros
  [[ $2 != arm64-v8a ]] || ws=$out/ros-arm
  if [[ ${WITH_LANELET:-ON} == ON ]]; then scripts/setup_lanelet.sh; fi
  scripts/build_ros_android.sh "$2"
  extra=(-e ROS_PREFIX=/ros -v "$ws/install:/ros:ro")
fi
docker run --rm --cpu-shares 256 -e WITH_LANELET="${WITH_LANELET:-ON}" "${extra[@]}" --network none -u "$(id -u):$(id -g)" -e WITH_PERCEPTION="${WITH_PERCEPTION:-ON}" -e JOBS="${JOBS:-10}" \
  -v "$PWD:/src:ro" -v "$out/docker:/src/.android/docker" -v "$msgs:/messages:ro" godot-rviz-ndk "$2"
cp "$out/docker/$2/libviewer.so" "$out/$2/"
