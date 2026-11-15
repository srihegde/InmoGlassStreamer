#!/usr/bin/env bash
# Fetches ORB-SLAM3 (GPL-3.0) at a pinned commit, applies tools/third_party/orbslam3-patches and makes
# the binary vocabulary. Both outputs are git-ignored:
#   phone-reconstruction/src/main/cpp/slam/third_party/ORB_SLAM3   patched sources
#   phone-reconstruction/src/main/assets/ORBvoc.bin                vocabulary, checked against its SHA-256
#
# The vocabulary converter is built from the patched sources with the host toolchain (CMake, a C++17
# compiler, Homebrew eigen@3 and opencv@4), into build/host-slam. The archive is cached in
# build/downloads. Each step is skipped when its output is already there and current; FORCE=1 redoes all.
set -euo pipefail

COMMIT="4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4"   # master, 10 Feb 2022 (V1.0 plus a docs change)
URL="https://github.com/UZ-SLAMLab/ORB_SLAM3/archive/$COMMIT.tar.gz"
ARCHIVE_SHA256="b69fe1809588a8610580db1d5e6b77c63b5e4b5b47abc16ed839e93fbc7e7ddf"
VOCAB_SHA256="ec1816864a6df4699364f390b458c8d7194cea808e49e3d69a961c039f81faf6"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PATCHES="$ROOT/tools/third_party/orbslam3-patches"
SLAM_DIR="$ROOT/phone-reconstruction/src/main/cpp/slam"
DEST="$SLAM_DIR/third_party/ORB_SLAM3"
VOCAB="$ROOT/phone-reconstruction/src/main/assets/ORBvoc.bin"
BUILD="$ROOT/build/host-slam"
ARCHIVE="$ROOT/build/downloads/ORB_SLAM3-$COMMIT.tar.gz"
# Only what the build, the licences and the EuRoC settings need; the archive also holds 1.3 GB of examples.
KEEP=(CMakeLists.txt LICENSE README.md Dependencies.md include src Thirdparty Vocabulary
      Examples/Monocular-Inertial/EuRoC.yaml Examples/Monocular-Inertial/mono_inertial_euroc.cc)

sha_of() { shasum -a 256 "$1" | awk '{print $1}'; }
# The commit and every patch's checksum: the sources are current when their stamp matches.
stamp() { { echo "$COMMIT"; for p in "$PATCHES"/*.patch; do echo "$(basename "$p") $(sha_of "$p")"; done; }; }

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

if [ "${FORCE:-0}" != "1" ] && [ -f "$DEST/.fetched" ] && [ "$(cat "$DEST/.fetched")" = "$(stamp)" ]; then
    echo "Already fetched and patched: $DEST"
else
    if [ "${FORCE:-0}" = "1" ] || [ ! -f "$ARCHIVE" ] || [ "$(sha_of "$ARCHIVE")" != "$ARCHIVE_SHA256" ]; then
        mkdir -p "$(dirname "$ARCHIVE")"
        echo "Downloading $URL"
        curl -L --fail -o "$ARCHIVE.part" "$URL"
        mv "$ARCHIVE.part" "$ARCHIVE"
    fi
    ACTUAL="$(sha_of "$ARCHIVE")"
    if [ "$ACTUAL" != "$ARCHIVE_SHA256" ]; then
        rm -f "$ARCHIVE"
        echo "Checksum mismatch for the archive: expected $ARCHIVE_SHA256, got $ACTUAL" >&2
        exit 1
    fi

    # Extract and patch outside the repository, then swap the result into place.
    TREE="$WORK/ORB_SLAM3"
    mkdir -p "$TREE"
    tar -xzf "$ARCHIVE" -C "$TREE" --strip-components=1 "${KEEP[@]/#/ORB_SLAM3-$COMMIT/}"
    for p in "$PATCHES"/*.patch; do
        echo "Applying $(basename "$p")"
        patch -d "$TREE" -p1 -F0 -N -s -i "$p"
    done
    stamp > "$TREE/.fetched"
    rm -rf "$DEST"
    mkdir -p "$(dirname "$DEST")"
    mv "$TREE" "$DEST"
    echo "OK: $DEST"
fi

if [ "${FORCE:-0}" != "1" ] && [ -f "$VOCAB" ] && [ "$(sha_of "$VOCAB")" = "$VOCAB_SHA256" ]; then
    echo "Already verified: $VOCAB"
    exit 0
fi
rm -f "$VOCAB"
cmake -S "$SLAM_DIR" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build "$BUILD" --target bin_vocabulary
tar -xzf "$DEST/Vocabulary/ORBvoc.txt.tar.gz" -C "$WORK"
mkdir -p "$(dirname "$VOCAB")"
"$BUILD/bin_vocabulary" "$WORK/ORBvoc.txt" "$VOCAB.part"
ACTUAL="$(sha_of "$VOCAB.part")"
if [ "$ACTUAL" != "$VOCAB_SHA256" ]; then
    rm -f "$VOCAB.part"
    echo "Checksum mismatch for the vocabulary: expected $VOCAB_SHA256, got $ACTUAL" >&2
    exit 1
fi
mv "$VOCAB.part" "$VOCAB"
echo "OK: $VOCAB"
