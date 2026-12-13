#!/usr/bin/env bash
# Run against a single isolated --map fixture. Installs the test APK on an emulator only.
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
serial=${ANDROID_SERIAL:-emulator-5554}
[[ $serial =~ ^emulator-[0-9]+$ ]] || { echo "Select an emulator with ANDROID_SERIAL" >&2; exit 2; }
device=(adb -s "$serial")
godot=$(scripts/get_godot.sh)
export XDG_DATA_HOME=$out/data XDG_CONFIG_HOME=$out/config XDG_CACHE_HOME=$out/cache
mkdir -p "$out/results"
# The probe runs instead of Splash, without modifying any source resources.
p=$(mktemp -d "$out/contract.XXXXXXXX")
trap 'rm -rf -- "$p"' EXIT
tar --exclude=.godot -C godot-project -cf - . | tar -C "$p" -xf -
cp android/tests/contract.{gd,tscn} "$p/"
sed -i 's@res://Splash/Splash.tscn@res://contract.tscn@' "$p/project.godot"
sed -i 's@../.android/templates/@../templates/@' "$p/export_presets.cfg"
mkdir -p "$p/.godot"
echo res://addons/godot_rviz2/godot_rviz2.gdextension > "$p/.godot/extension_list.cfg"
"$godot" --headless --path "$p" --import >"$out/results/contract-import.log" 2>&1
timeout 45 "$godot" --headless --path "$p" >"$out/results/contract-linux.log" 2>&1
grep -F 'Fixture contract PASS' "$out/results/contract-linux.log"
"$godot" --headless --path "$p" --export-debug Android "$out/dist/contract.apk" >"$out/results/contract-export.log" 2>&1
# Preserve the normal viewer and its private DDS settings.
test -s "$out/dist/viewer.apk"
restore_viewer() {
  rm -rf -- "$p"
  ANDROID_SERIAL=$serial APK="$out/dist/viewer.apk" scripts/install_android.sh
}
trap restore_viewer EXIT
since=$("${device[@]}" shell date '+%m-%d\ %H:%M:%S' | tr -d '\r')
ANDROID_SERIAL=$serial APK="$out/dist/contract.apk" scripts/install_android.sh
for _ in {1..40}; do
  "${device[@]}" logcat -d -T "$since.000" -s godot:I > "$out/results/contract-android.log"
  if grep -F 'Fixture contract PASS' "$out/results/contract-android.log"; then exit 0; fi
  sleep 1
done
echo "See $out/results/contract-android.log" >&2
exit 1
