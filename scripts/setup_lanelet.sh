#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.android"
rev=ae39c8d673264afac2339c4f0252df53a7ba82dd
if [[ ! -d lanelet/.git ]]; then
  git clone --depth 1 --branch 1.2.3 https://github.com/fzi-forschungszentrum-informatik/Lanelet2 lanelet
fi
test "$(git -C lanelet rev-parse HEAD)" = "$rev"
if [[ ! -f map-deps/boost_1_83_0/LICENSE_1_0.txt ]]; then
  if [[ ! -f boost.tar.bz2 ]]; then
    curl -fsSL https://archives.boost.io/release/1.83.0/source/boost_1_83_0.tar.bz2 -o boost.tar.bz2.part
    mv boost.tar.bz2.part boost.tar.bz2
  fi
  echo "6478edfe2f3305127cffe8caf73ea0176c53769f4bf1585be237eb30798c3b8e  boost.tar.bz2" | sha256sum -c -
  tmp=$(mktemp -d)
  tar -C "$tmp" -xjf boost.tar.bz2 boost_1_83_0/{boost,libs/serialization/src,LICENSE_1_0.txt}
  mkdir -p map-deps
  mv "$tmp/boost_1_83_0" map-deps/
  rmdir "$tmp"
fi
if [[ ! -d geographiclib/.git ]]; then
  git clone --depth 1 --branch v2.3 https://github.com/geographiclib/geographiclib
fi
test "$(git -C geographiclib rev-parse HEAD)" = 849284b9620b2ee4f0b9841b6822c67f9d0fa0c2
# Copy only the Autoware traffic light primitive. The checkout stays read-only.
root=${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_lanelet2_extension
ext=autoware_lanelet2_extension
headers=include/$ext/regulatory_elements
mkdir -p "$ext/$headers"
cp "$root/$ext/$headers"/{Forward,autoware_traffic_light}.hpp "$ext/$headers/"
cp "$root/$ext/lib/autoware_traffic_light.cpp" "$root/LICENSE" "$ext/"
