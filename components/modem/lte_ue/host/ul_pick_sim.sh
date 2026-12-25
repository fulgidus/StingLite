#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host simulation of the 20 MHz uplink rule s3_lte_ul_pick (ul_pick_sim.c), plain and under ASan/UBSan.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
ue=$repo/components/modem/lte_ue
out=${OUT:-$here/build}
mkdir -p "$out"
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -I$ue -I$repo/components/common/lte_sec/include"
# shellcheck disable=SC2086
${CC:-cc} $flags -fsanitize=address,undefined -fno-sanitize-recover=all \
  "$here/ul_pick_sim.c" "$ue/s3_lte_attach.c" "$ue/s3_lte_dl.c" -o "$out/ul_pick_sim" 2> "$out/ul_pick_sim.cc.log" ||
  { tail -20 "$out/ul_pick_sim.cc.log"; exit 1; }
"$out/ul_pick_sim"
