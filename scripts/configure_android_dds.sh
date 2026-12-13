#!/usr/bin/env bash
# Configure the debug APK only. Never change an OS address, MTU or ECU.
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
device=(adb -s "${ANDROID_SERIAL:?Set ANDROID_SERIAL from adb devices}")
pkg=org.godotrviz.viewer
if [[ ${1:-} == --inspect ]]; then
  "${device[@]}" shell ip -4 -o addr show
  if ! "${device[@]}" shell ip link show 2>/dev/null; then
    "${device[@]}" shell dumpsys connectivity | grep -oE 'InterfaceName: [^ ]+|MTU: [0-9]+' || true
  fi
  "${device[@]}" shell ip route
  exit
fi
ip=${1:?Pass the tablet IPv4 address and domain ID}
domain=${2:?Pass the ROS domain ID}
peer=${3:-}
cfg=$(mktemp)
trap 'rm -f "$cfg"' EXIT
python3 android/vehicle_dds.py "$ip" "$domain" "$peer" > "$cfg"
addresses=$("${device[@]}" shell ip -4 -o addr show)
iface=$(awk -v ip="$ip" '$3=="inet" {split($4,a,"/"); if (a[1]==ip) print $2}' <<<"$addresses")
[[ -n $iface ]] || { echo "Tablet has no address $ip. Configure Ethernet in Android Settings first." >&2; exit 1; }
echo "DDS interface: $iface ($ip), domain $domain, additional peer: ${peer:-none}"
if [[ ${APPLY:-0} != 1 ]]; then
  cat "$cfg"
  echo "Preview only. Set APPLY=1 to save and restart the debug viewer."
  exit
fi
"${device[@]}" shell run-as "$pkg" mkdir -p files
"${device[@]}" shell 'run-as org.godotrviz.viewer sh -c "cat > files/dds.new && mv files/dds.new files/dds.cfg"' < "$cfg"
"${device[@]}" shell am force-stop "$pkg"
"${device[@]}" shell am start -W -n "$pkg/com.godot.game.GodotAppLauncher"
