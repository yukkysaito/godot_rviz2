#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
device=(adb -s "${ANDROID_SERIAL:-emulator-5554}")
mkdir -p "$out/results"
pid=$("${device[@]}" shell pidof org.godotrviz.viewer | tr -d '\r')
"${device[@]}" logcat -d --pid="$pid" -s godot:V AndroidRuntime:E > "$out/results/logcat.txt"
"${device[@]}" exec-out screencap -p > "$out/results/screen.png"
file "$out/results/screen.png"
grep -m1 'rclcpp ready' "$out/results/logcat.txt"
grep -m1 'Trajectory received' "$out/results/logcat.txt"
if [[ ${1:-} == --map ]]; then
  grep -m1 'Lanelet2 loaded:' "$out/results/logcat.txt"
fi
