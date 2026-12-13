#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source scripts/android_test_env.sh
if [[ ${1:-} == --map && ! -s .android/intersection.bin ]]; then scripts/build_map_fixture.sh; fi
unset ROS_LOCALHOST_ONLY
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=57
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface autodetermine="true"/><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>0</ParticipantIndex><Peers><Peer address="127.0.0.1:21660"/><Peer address="127.0.0.1:21662"/><Peer address="127.0.0.1:21680"/></Peers></Discovery></Domain></CycloneDDS>'
if [[ ${1:-} == --adapter ]]; then
  "${AUTOWARE_ROOT:-$HOME/workspace/autoware}/install/autoware_trajectory_adapter/lib/autoware_trajectory_adapter/autoware_trajectory_adapter_node" --ros-args -r "~/output/trajectory:=/planning/trajectory" &
  adapter=$!
  trap 'kill "$adapter" 2>/dev/null || true' EXIT
  export CYCLONEDDS_URI=${CYCLONEDDS_URI/Index>0/Index>1}
  python3 android/publish.py --adapter
  exit
fi
exec python3 android/publish.py "$@"
