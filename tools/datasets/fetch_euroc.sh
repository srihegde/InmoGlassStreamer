#!/usr/bin/env bash
# Downloads and extracts the EuRoC MAV sequence V1_01_easy (ASL format) into ~/datasets/euroc (or $EUROC_DIR).
#
# The ETH server that hosted each sequence on its own (robotics.ethz.ch/~asl-datasets) is retired. Since
# 2024 the dataset is on the ETH Research Collection, https://doi.org/10.3929/ethz-b-000690084
# ("In Copyright - Non-Commercial Use Permitted"; cite Burri et al., IJRR 2016), as one zip per
# environment. V1_01_easy.zip (1.1 GB) is stored deflated inside vicon_room1.zip (6 GB), so this script
# downloads only that member's byte range, inflates it and checks its CRC-32 and SHA-256, instead of
# downloading the whole archive. The offsets come from vicon_room1.zip's central directory (MD5
# 5ce06b405827e453a82523d3ca9c2fd0, the bitstream's ETag). If ETH ever replaces the archive, the checks
# fail; then download vicon_room1.zip whole from the record and unzip vicon_room1/V1_01_easy/V1_01_easy.zip.
set -euo pipefail

URL="https://www.research-collection.ethz.ch/server/api/core/bitstreams/02ecda9a-298f-498b-970c-b7c44334d880/content"
NAME="V1_01_easy"
DATA_START=1540401978            # first byte of the deflated member
DATA_END=2689937329              # last byte (DATA_START + compressed size 1149535352 - 1)
CRC32="1abe6a0d"
SHA256="a920fe5b5e69a6ad19b32f1cfaf90ac2f59d45dfd1ca18cc9722e07684ba45fa"

EUROC_DIR="${EUROC_DIR:-$HOME/datasets/euroc}"
DEST="$EUROC_DIR/$NAME"

if [ -d "$DEST/mav0" ]; then
    echo "Already present: $DEST"
    exit 0
fi

mkdir -p "$EUROC_DIR"
ZIP="$EUROC_DIR/$NAME.zip"
PART="$ZIP.part"
trap 'rm -f "$PART"' EXIT
rm -f "$PART"

echo "Downloading $NAME.zip (bytes $DATA_START-$DATA_END of $URL)"
curl -L --fail -A "Mozilla/5.0" -r "$DATA_START-$DATA_END" "$URL" | python3 -I -c '
import sys, zlib
inflater, crc = zlib.decompressobj(-15), 0
with open(sys.argv[1], "wb") as out:
    for chunk in iter(lambda: sys.stdin.buffer.read(1 << 20), b""):
        data = inflater.decompress(chunk)
        crc = zlib.crc32(data, crc)
        out.write(data)
    data = inflater.flush()
    crc = zlib.crc32(data, crc)
    out.write(data)
if not inflater.eof or f"{crc:08x}" != sys.argv[2]:
    sys.exit(f"Bad download: CRC-32 {crc:08x}, expected {sys.argv[2]}")
' "$PART" "$CRC32"

ACTUAL="$(shasum -a 256 "$PART" | awk '{print $1}')"
if [ "$ACTUAL" != "$SHA256" ]; then
    echo "Checksum mismatch: expected $SHA256, got $ACTUAL" >&2
    exit 1
fi
mv "$PART" "$ZIP"

mkdir -p "$DEST"
unzip -q "$ZIP" -d "$DEST"
rm -f "$ZIP"
echo "OK: $DEST"
