#!/usr/bin/env bash
# Run from a clean terminal with the simulator workspace already sourced.
set -e
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
: "${1:?Pass the planning_simulator.launch.xml arguments (map_path:=... etc.)}"
export ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/android/simulator.xml"
PARTIAL_MAP=${PARTIAL_MAP:-true} DDS_INDEX=119 scripts/emulator_dds.sh
exec ros2 launch autoware_launch planning_simulator.launch.xml "$@"
