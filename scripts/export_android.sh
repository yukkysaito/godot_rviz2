#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
godot=$(scripts/get_godot.sh)
project=$PWD/godot-project
v=$project/addons/godot_rviz2/android
mkdir -p "$v" "$out/dist"
[[ -f $out/x86_64/libviewer.so || -f $out/arm64-v8a/libviewer.so ]] || { echo "Build an Android ABI first" >&2; exit 1; }
cp LICENSE "$v/LICENSE-project"
for source in geometry2 console_bridge autoware_lanelet2_extension; do
  if [[ -f $out/$source/LICENSE ]]; then cp "$out/$source/LICENSE" "$v/LICENSE-$source"; fi
done
cp godot_rviz2/thirdparty/godot-cpp/LICENSE.md "$v/LICENSE-godot-cpp"
cp "$out/cyclonedds/LICENSE" "$v/LICENSE-CycloneDDS"
if [[ -f $out/map-deps/boost_1_83_0/LICENSE_1_0.txt ]]; then
  cp "$out/map-deps/boost_1_83_0/LICENSE_1_0.txt" "$v/LICENSE-Boost"
  cp "$out/lanelet/LICENSE" "$v/LICENSE-Lanelet2"
  cp "$out/geographiclib/LICENSE.txt" "$v/LICENSE-GeographicLib"
  cp "$out/geographic_info/geographic_msgs/package.xml" "$v/LICENSE-geographic_msgs"
  cp godot_rviz2/thirdparty/mapbox/LICENSE "$v/LICENSE-earcut"
  docker run --rm --network none --entrypoint cat godot-rviz-ndk /usr/share/doc/libeigen3-dev/copyright > "$v/LICENSE-Eigen"
fi
cp "${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_msgs/LICENSE" "$v/LICENSE-Autoware"
for notice in LICENSE NOTICE; do
  cp "${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_adapi_msgs/$notice" "$v/LICENSE-ADAPI-$notice"
done
for ws in "$out/ros" "$out/ros-arm"; do
  if [[ -d $ws/src ]]; then
    for notice in "$ws"/src/*/{LICENSE*,NOTICE*} "$ws"/build/libyaml_vendor/*/src/*/License; do
      [[ -f $notice ]] || continue
      cp "$notice" "$v/LICENSE-$(basename "$(dirname "$notice")")-$(basename "$notice")"
    done
    break
  fi
done
for abi in x86_64 arm64-v8a; do
 if [[ -f $out/$abi/libviewer.so ]]; then
   cp "$out/$abi/libviewer.so" "$v/libviewer.${abi%-v8a}.so"
 else
   rm -f "$v/libviewer.${abi%-v8a}.so"
 fi
done
python3 android/dependencies.py
find "$v/ros" -name "*.so" -exec "$ANDROID_HOME/ndk/28.2.13676358/toolchains/llvm/prebuilt/linux-x86_64/bin/llvm-strip" --strip-unneeded {} +
: "${JAVA_HOME:?Install a JDK or set JAVA_HOME}"
export ANDROID_ADB_SERVER_PORT=5041
apk=$out/dist/viewer.apk
if [[ ${1:-} == --vehicle || ${1:-} == --prepare-vehicle ]]; then
  python3 android/vehicle_dds.py "${TABLET_IP:?Set TABLET_IP}" "${ROS_DOMAIN_ID:?Set ROS_DOMAIN_ID}" "${ECU_PEER:-}" > "$v/dds.cfg"
  apk=$out/dist/viewer-vehicle.apk
else
cat > "$v/dds.cfg" <<CFG
[ros]
domain=${ROS_DOMAIN_ID:-0}
topic="${TOPIC:-/planning/trajectory}"
pointcloud_map=${POINTCLOUD_MAP:-false}
partial_map=${PARTIAL_MAP:-false}
partial_map_radius=${PARTIAL_MAP_RADIUS:-120}
cloud="${CLOUD_TOPIC-/perception/obstacle_segmentation/pointcloud}"
xml=$(python3 -c 'import json,os;print(json.dumps(os.getenv("DDS_XML","")))')
CFG
fi
export XDG_DATA_HOME=$out/data XDG_CONFIG_HOME=$out/config XDG_CACHE_HOME=$out/cache
mkdir -p "$XDG_CONFIG_HOME/godot"
if [[ ! -s "$XDG_CONFIG_HOME/godot/editor_settings-4.7.tres" ]]; then
cat > "$XDG_CONFIG_HOME/godot/editor_settings-4.7.tres" <<CFG
[gd_resource type="EditorSettings" format=3]
[resource]
export/android/android_sdk_path = "$ANDROID_HOME"
export/android/java_sdk_path = "$JAVA_HOME"
export/android/shutdown_adb_on_exit = false
CFG
fi
if [[ ${1:-} == --prepare || ${1:-} == --prepare-vehicle ]]; then exit 0; fi
# A temporary project keeps renderer experiments out of the shared editor settings.
case ${ANDROID_RENDERER:-gl_compatibility} in
  gl_compatibility) ;;
  mobile|forward_plus)
    stage=$(mktemp -d "$out/render.XXXXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    tar --exclude=.godot -C "$project" -cf - . | tar -C "$stage" -xf -
    project=$stage
    sed -i "s/^renderer\/rendering_method.android=.*/renderer\/rendering_method.android=\"${ANDROID_RENDERER}\"/" "$project/project.godot"
    # Swappy fails to present Vulkan frames on the emulator.
    printf "\n[display]\nwindow/frame_pacing/android/enable_frame_pacing=false\n" >> "$project/project.godot"
    sed -i 's@../.android/templates/@../templates/@' "$project/export_presets.cfg"
    mkdir -p "$project/.godot"
    echo res://addons/godot_rviz2/godot_rviz2.gdextension > "$project/.godot/extension_list.cfg"
    apk=${apk%.apk}-$ANDROID_RENDERER.apk
    ;;
  *) echo "Expected gl_compatibility, mobile or forward_plus" >&2; exit 2 ;;
esac
"$godot" --headless --path "$project" --import
"$godot" --headless --path "$project" --export-debug Android "$apk"
"$ANDROID_HOME/build-tools/35.0.0/apksigner" verify "$apk"
python3 android/verify_apk.py "$apk"
