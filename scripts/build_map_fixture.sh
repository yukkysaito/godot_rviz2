#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p .android
ros=/opt/ros/jazzy
lib=$ros/lib/$(gcc -print-multiarch)
map=${1:-${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_core/testing/autoware_test_utils/test_map/intersection/lanelet2_map.osm}
g++ -std=c++17 -O0 -g0 -I"$ros/include" -I/usr/include/eigen3 android/map_fixture.cpp \
  -L"$lib" -Wl,-rpath,"$lib" -llanelet2_io -llanelet2_core -lboost_serialization -o .android/map_fixture
.android/map_fixture "$map" .android/intersection.bin
