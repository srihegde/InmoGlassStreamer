#!/usr/bin/env bash
# Puts a calibration JSON where the phone app reads it:
#   /sdcard/Android/data/com.example.inmoglassstreamer.reconstruction/files/calibration/<deviceId>_<w>x<h>.json
#
#   tools/calibration/install.sh <calibration.json>
#
# The file is checked first (calibrate.py name) and pushed under the name the phone looks for, taken from
# the JSON's deviceId, width and height. Then the folder is created, the file pushed and its size checked.
# Environment: ADB (default: adb on PATH, else the Android SDK's), ADB_SERIAL (default: the Pixel 8a),
# PYTHON (default: tools/replay/.venv/bin/python).
set -euo pipefail

if [ $# -ne 1 ]; then
  echo "usage: $0 <calibration.json>" >&2
  exit 2
fi
JSON=$1
if [ ! -f "$JSON" ]; then
  echo "No such file: $JSON" >&2
  exit 2
fi

HERE=$(cd "$(dirname "$0")" && pwd)
PYTHON=${PYTHON:-$HERE/../replay/.venv/bin/python}
if [ -z "${ADB:-}" ]; then
  ADB=$(command -v adb || true)
  [ -n "$ADB" ] || ADB="$HOME/Library/Android/sdk/platform-tools/adb"
fi
SERIAL=${ADB_SERIAL:-45221JEKB01860}
APP=com.example.inmoglassstreamer.reconstruction
DIR=/sdcard/Android/data/$APP/files/calibration

# Stops here, with calibrate.py's message, if the JSON is not a valid calibration.
NAME=$("$PYTHON" "$HERE/calibrate.py" name "$JSON")
# The name goes into commands that the phone's shell runs, so keep it to plain characters.
if [[ ! $NAME =~ ^[A-Za-z0-9._:@+-]+$ ]]; then
  echo "The file name $NAME has characters that are not safe to pass to the phone's shell" >&2
  exit 1
fi
REMOTE=$DIR/$NAME

adb() { "$ADB" -s "$SERIAL" "$@"; }

adb shell mkdir -p "$DIR"
adb push "$JSON" "$REMOTE"
adb shell ls -l "$REMOTE"

LOCAL_SIZE=$(wc -c < "$JSON" | tr -d ' ')
REMOTE_SIZE=$(adb shell stat -c %s "$REMOTE" | tr -d '\r')
if [ "$LOCAL_SIZE" != "$REMOTE_SIZE" ]; then
  echo "The phone's copy is $REMOTE_SIZE bytes, the file is $LOCAL_SIZE: the push did not complete" >&2
  exit 1
fi
echo "Installed $NAME on $SERIAL"
