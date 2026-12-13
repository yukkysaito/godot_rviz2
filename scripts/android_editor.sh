#!/usr/bin/env bash
# Use the same SDK and isolated editor settings as the CLI export.
set -e
source "$(dirname "$0")/android_env.sh"
cd "$out/.."
godot=$(scripts/get_godot.sh)
export XDG_DATA_HOME=$out/data XDG_CONFIG_HOME=$out/config XDG_CACHE_HOME=$out/cache
exec "$godot" --editor --path "$PWD/godot-project" "$@"
