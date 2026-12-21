#!/bin/sh
# Build the Cardputer ADV app binary for the M5 Launcher: the launcher installs the app .bin directly
# (it starts with 0xE9, 8 MB flash flavour), not a merged image. Output: cell_scan-cardputer.bin at the
# repo root (not committed: in .gitignore).
set -eu
: "${IDF_PATH:=/opt/data/home/esp-idf-v6.1.1}"
: "${BUILD_DIR:=/opt/data/build_cardputer}"
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo=$(CDPATH= cd -- "$here/.." && pwd)
. "$IDF_PATH/export.sh" >/dev/null 2>&1
cd "$repo/apps/cell_scan"
idf.py -B "$BUILD_DIR" -DCARDPUTER=1 set-target esp32s3 build
cp "$BUILD_DIR/cell_scan.bin" "$repo/cell_scan-cardputer.bin"
