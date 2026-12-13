#!/usr/bin/env bash
set -eu
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
name=${AVD_NAME:-rviz${API:-28}}
if [[ ! -e $ANDROID_AVD_HOME/$name.ini ]]; then
  echo no | avdmanager create avd -n "$name" -k "$image"
  printf '\nhw.lcd.width=960\nhw.lcd.height=540\nhw.lcd.density=200\n' >> "$ANDROID_AVD_HOME/$name.avd/config.ini"
fi
accel=on
if [[ ! -w /dev/kvm ]]; then accel=off; export ANDROID_I_WANT_MY_TCG=yes; fi
adb start-server
exec emulator "@$name" -port "${PORT:-5554}" -no-snapshot -no-audio -no-boot-anim \
  -accel "$accel" -gpu "${GPU:-host}" -memory "${AVD_MEMORY:-2048}" -cores "${AVD_CORES:-2}" -feature -Wifi "$@"
