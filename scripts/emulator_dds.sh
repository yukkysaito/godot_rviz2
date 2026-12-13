#!/usr/bin/env bash
# Fixed participants for one test publisher and one emulator on test domain 57.
set -eu
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
device=(adb -s "${ANDROID_SERIAL:-emulator-5554}")
index=${DDS_INDEX:-10}
[[ $index =~ ^[1-9][0-9]?$|^1[01][0-9]$ ]] || exit 2
meta=$((21660 + 2 * index))
for port in "$meta" "$((meta + 1))"; do
  "${device[@]}" emu redir del udp:$port >/dev/null 2>&1 || true
  "${device[@]}" emu redir add udp:$port:$port
done
cat > "$out/guest.cfg" <<CFG
[ros]
domain=57
topic="/planning/trajectory"
pointcloud_map=${POINTCLOUD_MAP:-false}
partial_map=${PARTIAL_MAP:-false}
partial_map_radius=${PARTIAL_MAP_RADIUS:-120}
cloud="${CLOUD_TOPIC:-/perception/obstacle_segmentation/pointcloud}"
xml="<CycloneDDS><Domain><General><NetworkInterfaceAddress>${IFACE:-eth0}</NetworkInterfaceAddress><AllowMulticast>false</AllowMulticast><ExternalNetworkAddress>127.0.0.1</ExternalNetworkAddress></General><Discovery><ParticipantIndex>${index}</ParticipantIndex><Peers><Peer address='10.0.2.2:21660'/></Peers></Discovery></Domain></CycloneDDS>"
CFG
"${device[@]}" shell run-as org.godotrviz.viewer mkdir -p files
"${device[@]}" shell 'run-as org.godotrviz.viewer sh -c "cat > files/dds.cfg"' < "$out/guest.cfg"
"${device[@]}" shell am force-stop org.godotrviz.viewer
"${device[@]}" shell am start -n org.godotrviz.viewer/com.godot.game.GodotAppLauncher
