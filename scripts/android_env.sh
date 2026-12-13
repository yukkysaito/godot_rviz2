# Source without changing the caller's working directory.
out="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/.android"
export ANDROID_HOME=$out/sdk ANDROID_USER_HOME=$out/user ANDROID_AVD_HOME=$out/avd
export PATH=$ANDROID_HOME/cmdline-tools/latest/bin:$ANDROID_HOME/platform-tools:$ANDROID_HOME/emulator:$PATH
if [[ -z ${JAVA_HOME:-} ]] && command -v javac >/dev/null; then
  JAVA_HOME=$(dirname "$(dirname "$(readlink -f "$(command -v javac)")")")
  export JAVA_HOME
fi
mkdir -p "$ANDROID_AVD_HOME" "$ANDROID_USER_HOME"
image="system-images;android-${API:-28};${SYSTEM_IMAGE_TAG:-default};x86_64"
