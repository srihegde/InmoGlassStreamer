#!/usr/bin/env bash
# Lets the 3DRecon phone app run on an Apple-silicon Mac's emulator. See README.md.
# Builds libsvehide.so if needed, then points the app's launch at it. Emulator only.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=common.sh
. "$here/common.sh"
require_emulator

lib="$here/libsvehide.so"
if [ ! -f "$lib" ] || [ "$here/shim.c" -nt "$lib" ]; then
    ndk="${ANDROID_NDK_HOME:-$HOME/Library/Android/sdk/ndk/30.0.16248370}"
    clang="$ndk/toolchains/llvm/prebuilt/darwin-x86_64/bin/aarch64-linux-android31-clang"
    [ -x "$clang" ] || { echo "NDK clang not found at $clang (set ANDROID_NDK_HOME)." >&2; exit 1; }
    "$clang" -shared -fPIC -O2 -o "$lib" "$here/shim.c" -llog -ldl
    echo "Built $lib"
fi

adb_ root
adb_ wait-for-device
adb_ push "$lib" "$REMOTE_LIB"
adb_ shell chmod 755 "$REMOTE_LIB"
adb_ shell setenforce 0
adb_ shell setprop "$PROP" "LD_PRELOAD=$REMOTE_LIB"
echo "SVE hidden for the app on $SERIAL. Launch the app afresh (am force-stop first); run disable.sh when done."
