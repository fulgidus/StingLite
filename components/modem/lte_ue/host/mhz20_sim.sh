#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host simulation of the 20 MHz phone (mhz20_sim.c), built and run as phone10_sim.sh does, after the test of its timing measure
# and of its headroom (lte20_refine_test.c, lte20_loud_test.c, on the real lte20_front.c).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
modem=${MODEM:-$here/../..}
common=${COMMON:-$here/../../../common}
enb=$common/../tower/enb/host
out=${OUT:-$here/build}
mkdir -p "$out/inc"
: > "$out/inc/sdkconfig.h"
for t in refine loud; do
# shellcheck disable=SC2086
${CC:-cc} -O2 -w -D_GNU_SOURCE '-Dheap_caps_aligned_alloc(to,n,caps)=aligned_alloc(to,n)' -I"$out/inc" -I"$enb/stub" \
 -I"$modem/lte20" -I"$modem/lte20/include" -I"$common/lte_phy" -I"$common/lte_phy/include" -I"$common/esp_sdr/include" -I"$common/sdr_os/include" \
 "$here/lte20_${t}_test.c" "$modem/lte20/lte20_front.c" "$common/lte_phy/dft_pruned.c" "$enb/host_stubs.c" -ffunction-sections \
 -Wl,--gc-sections,--unresolved-symbols=ignore-all,-z,muldefs -lm -o "$out/lte20_${t}_test"
"$out/lte20_${t}_test"
done
SIM=mhz20_sim exec sh "$here/phone10_sim.sh" "$@"
