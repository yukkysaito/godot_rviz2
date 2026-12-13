#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
abi=${1:?provide x86_64 or arm64-v8a}
case "$abi" in
 x86_64) ws=$out/ros ;;
 arm64-v8a) ws=$out/ros-arm ;;
 *) exit 2 ;;
esac
mkdir -p "$ws/src"
if [[ ! -f $ws/imported ]]; then
  vcs import --workers 6 "$ws/src" < android/humble.repos
  touch "$ws/imported"
fi
source scripts/android_messages.sh android
docker run --rm --cpu-shares 128 -e WITH_LANELET="${WITH_LANELET:-ON}" -e WITH_PERCEPTION="${WITH_PERCEPTION:-ON}" -u "$(id -u):$(id -g)" --entrypoint bash \
 -v "$ws:/work" -v "$PWD/android:/source:ro" \
 -v "$ANDROID_HOME/ndk/28.2.13676358:/ndk:ro" godot-rviz-ndk /source/ros-build.sh "$abi"
