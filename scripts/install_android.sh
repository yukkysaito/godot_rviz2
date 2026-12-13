#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
serial=${ANDROID_SERIAL:-emulator-5554}
device=(adb -s "$serial")
"${device[@]}" wait-for-device
until [[ $("${device[@]}" shell getprop sys.boot_completed | tr -d '\r') == 1 ]]; do sleep 5; done
"${device[@]}" shell 'ip -4 addr | grep inet'
"${device[@]}" push "${APK:-$out/dist/viewer.apk}" /data/local/tmp/godot-rviz.apk
"${device[@]}" shell pm install -r /data/local/tmp/godot-rviz.apk
"${device[@]}" shell rm /data/local/tmp/godot-rviz.apk
"${device[@]}" shell am start -W -n org.godotrviz.viewer/com.godot.game.GodotAppLauncher
