# Loaded by the two test runners from the repository root.
if [[ -f /opt/ros/jazzy/setup.bash && ${ROS_DISTRO:-jazzy} == jazzy ]]; then
  if [[ ${1:-} == --adapter ]]; then
    echo 'The isolated Jazzy fixture publishes Trajectory directly. Omit --adapter (requires a compatible Autoware installation).' >&2
    exit 2
  fi
  if [[ ${RVIZ_TEST_CLEAN:-0} != 1 ]]; then
    exec env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 RVIZ_TEST_CLEAN=1 \
      AUTOWARE_ROOT="${AUTOWARE_ROOT:-$HOME/workspace/autoware}" \
      bash "scripts/${BASH_SOURCE[1]##*/}" "$@"
  fi
  if [[ ! -f .android/host-jazzy/install/setup.bash || ( ${1:-} == --map && ! -d .android/host-jazzy/install/autoware_map_msgs ) ]]; then
    scripts/build_android_test_msgs.sh
  fi
  source .android/host-jazzy/install/setup.bash
else
  source "${AUTOWARE_ROOT:-$HOME/workspace/autoware}/install/setup.bash"
fi
