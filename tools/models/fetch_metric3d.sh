#!/usr/bin/env bash
# Downloads the Metric3D v2 LiteRT depth model into the phone-reconstruction assets.
#
# The file is downloaded to "<asset>.part", verified, and only then moved into place, so a failed
# or interrupted download never leaves a bad file at the asset path or overwrites a good one.
# Env overrides (for testing): METRIC3D_URL (download URL), FORCE=1 (download even if verified).
set -euo pipefail

URL="${METRIC3D_URL:-https://huggingface.co/mlboydaisuke/Metric3D-v2-LiteRT/resolve/main/metric3d_fp16.tflite}"
SHA256="5cf30fee327626708bab0f1962c0f1506ff05558ce4e374ca99188d693422db0"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DEST_DIR="$ROOT/phone-reconstruction/src/main/assets"
DEST="$DEST_DIR/metric3d_fp16.tflite"
PART="$DEST.part"

sha_of() { shasum -a 256 "$1" | awk '{print $1}'; }
verified() { [ -f "$1" ] && [ "$(sha_of "$1")" = "$SHA256" ]; }

if [ "${FORCE:-0}" != "1" ] && verified "$DEST"; then
    echo "Already verified: $DEST"
    exit 0
fi

mkdir -p "$DEST_DIR"
# Remove the partial download on any exit (failure, mismatch, interrupt); after a successful mv it is gone already.
trap 'rm -f "$PART"' EXIT
rm -f "$PART"

# A file at the asset path that does not verify is bad by definition, so it must not survive.
if [ -e "$DEST" ] && ! verified "$DEST"; then
    rm -f "$DEST"
fi

echo "Downloading $URL"
curl -L --fail -o "$PART" "$URL"

ACTUAL="$(sha_of "$PART")"
if [ "$ACTUAL" != "$SHA256" ]; then
    echo "Checksum mismatch: expected $SHA256, got $ACTUAL" >&2
    exit 1
fi

mv "$PART" "$DEST"
echo "OK: $DEST"
