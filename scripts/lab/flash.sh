#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# flash.sh <build dir>: flash an IDF build on the lab S3 (board.py: LAB_BOARD_MAC) and nothing else: esptool on its
# by-id port only, chip-id with the MAC checked, write-flash of the build's flash_args (bootloader, partition table,
# app), every region's hash verified, hard reset. DRY=1: print the commands only. Exit 0 = flashed.
set -u
LAB=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); ROOT=$(cd "$LAB/../.." && pwd)
# Python and esptool: the repository's own .venv, if somebody made one, else those of ESP-IDF (after its export.sh)
PY=$ROOT/.venv/bin/python; [ -x "$PY" ] || PY=python3
ESPTOOL=$ROOT/.venv/bin/esptool; [ -x "$ESPTOOL" ] || ESPTOOL=$(command -v esptool) ||
	{ echo "flash.sh: STOP: no esptool: first run . <esp-idf>/export.sh"; exit 1; }
B=$(realpath "${1:?usage: [DRY=1] flash.sh <build dir>}")
PORT=$("$PY" -I "$LAB/board.py" port) || exit 1
MAC=$("$PY" -I "$LAB/board.py" mac) || exit 1
DRY=${DRY:-}
die() { echo "flash.sh: STOP: $*"; exit 1; }
wait_port() { for _ in $(seq "$1"); do [ -e "$PORT" ] && { sleep 2; return 0; }; sleep 1; done; return 1; }

[ -f "$B/flash_args" ] || die "no build in $B"
args=$(tr '\n' ' ' < "$B/flash_args")   # the flash settings, then "<offset> <file>" per region
echo "+ $ESPTOOL --chip esp32s3 -p $PORT --before default-reset --after no-reset chip-id"
echo "+ cd $B && $ESPTOOL --chip esp32s3 -p $PORT --before default-reset --after hard-reset write-flash $args"
[ -n "$DRY" ] && exit 0
[ -e "$PORT" ] || die "$PORT missing (board not connected?)"
out=$B/flash_last.txt
"$ESPTOOL" --chip esp32s3 -p "$PORT" --before default-reset --after no-reset chip-id > "$out" 2>&1
grep -qi "MAC: *$MAC" "$out" || { cat "$out"; die "chip-id did not show MAC $MAC"; }
# shellcheck disable=SC2086
(cd "$B" && "$ESPTOOL" --chip esp32s3 -p "$PORT" --before default-reset --after hard-reset write-flash $args) 2>&1 | tee "$out"
[ "$(grep -c 'Hash of data verified' "$out")" = "$(grep -cE '^0x[0-9a-fA-F]+ ' "$B/flash_args")" ] ||
	die "write-flash: a region was not verified (see $out)"
wait_port 30 || die "$PORT gone after the flash"
echo "flashed $(grep -o 'LTE_BUILD_STAMP "[^"]*"' "$B/build_stamp/build_stamp.h")"
