#!/usr/bin/env bash
# Downloads and extracts the TUM RGB-D freiburg3_long_office_household sequence (CC BY 4.0).
set -euo pipefail

NAME="rgbd_dataset_freiburg3_long_office_household"
URL="https://cvg.cit.tum.de/rgbd/dataset/freiburg3/$NAME.tgz"
TUM_DIR="${TUM_DIR:-$HOME/datasets/tum}"

if [ -d "$TUM_DIR/$NAME" ]; then
    echo "Already present: $TUM_DIR/$NAME"
    exit 0
fi

mkdir -p "$TUM_DIR"
ARCHIVE="$TUM_DIR/$NAME.tgz"
echo "Downloading $URL"
curl -L --fail -o "$ARCHIVE" "$URL"
tar -xzf "$ARCHIVE" -C "$TUM_DIR"
rm -f "$ARCHIVE"
echo "OK: $TUM_DIR/$NAME"
