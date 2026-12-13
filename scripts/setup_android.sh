#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
git submodule update --init godot_rviz2/thirdparty/godot-cpp
if [[ ! -x $ANDROID_HOME/cmdline-tools/latest/bin/sdkmanager ]]; then
  mkdir -p "$ANDROID_HOME/cmdline-tools"
  curl -fLSs https://dl.google.com/android/repository/commandlinetools-linux-11076708_latest.zip -o "$out/tools.zip"
  echo "2d2d50857e4eb553af5a6dc3ad507a17adf43d115264b1afc116f95c92e5e258  $out/tools.zip" | sha256sum -c -
  unzip -qo "$out/tools.zip" -d "$out"
  mv "$out/cmdline-tools" "$ANDROID_HOME/cmdline-tools/latest"
fi
sdkmanager 'ndk;28.2.13676358' platform-tools 'build-tools;35.0.0' 'platforms;android-35' emulator "$image" "system-images;android-35;default;x86_64"
version=$(cat GODOT_VERSION)
editor=$(scripts/get_godot.sh)
archive=Godot_v${version}-stable_export_templates.tpz
if [[ ! -s $out/templates.tpz ]]; then
  curl -fLSs "https://github.com/godotengine/godot/releases/download/$version-stable/$archive" -o "$out/templates.tpz.part"
  mv "$out/templates.tpz.part" "$out/templates.tpz"
fi
echo "$(awk -v f="$archive" '$2==f {print $1}' "$(dirname "$editor")/SHA512-SUMS.txt")  $out/templates.tpz" | sha512sum -c -
unzip -qo "$out/templates.tpz" templates/android_debug.apk -d "$out"
rev=42aa6b6043308e8c23598fcee4d6f888a34e4604
if [[ ! -d $out/cyclonedds/.git ]]; then
  git init "$out/cyclonedds"
  git -C "$out/cyclonedds" fetch --depth=1 https://github.com/eclipse-cyclonedds/cyclonedds "$rev"
  git -C "$out/cyclonedds" checkout --detach FETCH_HEAD
fi
test "$(git -C "$out/cyclonedds" rev-parse HEAD)" = "$rev"
docker build -t godot-rviz-ndk android
