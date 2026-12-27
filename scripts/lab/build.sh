#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# build.sh <repo or worktree> <app: a folder of apps/> <build dir>: configure once, then ninja; prints warnings, stamp,
# image size. LTE_SOCKETS_LAB=1 / CELL_TOWER_LAB=1 in the environment: the lab build that may
# transmit (sdkconfig.lab);
# lte_sockets is then for the lab cell (private/lab_cell/sdkconfig.cell; the build stops without it).
# LTE_CELL_20MHZ=1: lte_sockets for 20 MHz cells (its lab cell: private/lab_cell/sdkconfig.cell20). Use them from the
# first configure on.
# IDF: the v6.1 tools (~/esp/esp-idf/export.sh) with the v6.1.1 sources (the v6.1.1 tools are not installed here).
W=$1; APP=$2; B=$3
unset IDF_PATH; . ~/esp/esp-idf/export.sh > /dev/null 2>&1 || exit 1
export IDF_PATH=~/esp/esp-idf-v6.1.1
if [ ! -f "$B/build.ninja" ]; then
  python $IDF_PATH/tools/idf.py -C "$W/apps/$APP" -B "$B" -D SDKCONFIG="$B/sdkconfig" set-target esp32s3 > "$B.configure.log" 2>&1 || { echo "configure failed"; tail -20 "$B.configure.log"; exit 1; }
fi
ninja -C "$B" > "$B.ninja.log" 2>&1; rc=$?
echo "$APP $B: ninja exit $rc, warnings $(grep -c 'warning:' "$B.ninja.log"), $(grep -o 'LTE_BUILD_STAMP "[^"]*"' "$B/build_stamp/build_stamp.h" 2>/dev/null), $(ls -la "$B"/*.bin 2>/dev/null | awk '{print $5, $9}' | tr '\n' ' ')"
exit $rc
