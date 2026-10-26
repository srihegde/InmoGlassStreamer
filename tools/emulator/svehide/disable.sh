#!/usr/bin/env bash
# Undoes enable.sh on the emulator: clears the launch property, removes the library, restores
# SELinux enforcement and un-roots adbd. Emulator only.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=common.sh
. "$here/common.sh"
require_emulator

# An empty value clears the property; the quotes keep the shell on the device from dropping it.
adb_ shell setprop "$PROP" "''" || true
adb_ shell rm -f "$REMOTE_LIB" || true
adb_ shell setenforce 1 || true
adb_ unroot || true
echo "SVE shim removed from $SERIAL."
