#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source scripts/android_test_env.sh
export ROS_DOMAIN_ID=58 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_LOCALHOST_ONLY
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
[[ -s .android/linux/libviewer.so ]] || scripts/build_android.sh --arch linux
v=$PWD/.android/transport-test
mkdir -p "$v/.godot"
printf 'config_version=5\n' >"$v/project.godot"
cp .android/linux/libviewer.so "$v/"
cat > "$v/mobile.gdextension" <<'CFG'
[configuration]
entry_symbol="mobile_init"
compatibility_minimum="4.7"
[libraries]
linux.x86_64="res://libviewer.so"
CFG
cat > "$v/probe.gd" <<'GD'
extends SceneTree
var bus := MobileDDS.new()
var path := false
var chatter := false
func _initialize():
	if bus.start(58, "/planning/trajectory", "", "") < 0:
		quit(1)
func _process(_time):
	var data := bus.poll()
	if data.has("chatter") and not chatter:
		print("chatter ", data.chatter)
		chatter = true
	if bus.has_new():
		path = not bus.get_trajectory_triangle_strip(1.8).is_empty()
		bus.set_old()
		if path: print("Trajectory received")
	if path and chatter: quit()
	return false
GD
g=$(scripts/get_godot.sh)
mkdir -p "$v/.godot"
echo res://mobile.gdextension > "$v/.godot/extension_list.cfg"
"$g" --headless --path "$v" --import > "$v/import.log" 2>&1
python3 android/publish.py >"$v/publisher.log" 2>&1 &
pub=$!
trap 'kill "$pub" 2>/dev/null || true' EXIT
timeout 30 "$g" --headless --path "$v" --script res://probe.gd --max-fps 30 >"$v/test.log" 2>&1
grep 'Trajectory received' "$v/test.log"
grep -m1 'chatter Ubuntu' "$v/test.log"
