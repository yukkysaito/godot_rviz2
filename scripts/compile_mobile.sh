#!/usr/bin/env bash
set -euo pipefail
abi=$1
dir=$PWD/.android/docker/$abi
mkdir -p "$dir"
if [[ -z ${ROS_PREFIX:-} ]]; then
  host=$PWD/.android/docker/host
  cmake -S .android/cyclonedds -B "$host" -DENABLE_SECURITY=NO -DENABLE_SSL=NO -DENABLE_LTO=OFF -DBUILD_DDSPERF=OFF
  cmake --build "$host" -j "${JOBS:-10}"
  python3 android/messages.py /messages > "$dir/wire.idl"
  "$host/bin/idlc" -o "$dir" "$dir/wire.idl"
fi
args=()
if [[ $abi != linux ]]; then
 args=(-DCMAKE_TOOLCHAIN_FILE="$PWD/.android/sdk/ndk/28.2.13676358/build/cmake/android.toolchain.cmake" -DANDROID_ABI="$abi" -DANDROID_PLATFORM=android-28 -DANDROID_STL=c++_shared)
fi
if [[ -n ${ROS_PREFIX:-} ]]; then args+=(-DWITH_LANELET="${WITH_LANELET:-ON}" -DWITH_PERCEPTION="${WITH_PERCEPTION:-ON}" -DROS_PREFIX="$ROS_PREFIX" -DGODOTCPP_DISABLE_EXCEPTIONS=OFF); else args+=(-DROS_PREFIX=); fi
cmake -S android -B "$dir" -DCMAKE_BUILD_TYPE=Release "${args[@]}"
cmake --build "$dir" -j "${JOBS:-10}" --target viewer
