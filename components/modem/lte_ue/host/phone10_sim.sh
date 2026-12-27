#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host simulation of the 10 MHz phone's timing against the S3 tower and a normal cell (phone10_sim.c), plain and under
# ASan/UBSan. phone10_sim.sh [phone10_sim's arguments]. MODEM, COMMON, TOWER: another tree's components, to compare.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
modem=${MODEM:-$repo/components/modem}
common=${COMMON:-$repo/components/common}
tower=${TOWER:-$repo/components/tower}
uicc=$repo/third_party/onomondo-uicc
ss=$uicc/src/softsim
out=${OUT:-$here/build}
sim=${SIM:-phone10_sim}
link=
mkdir -p "$out/inc"
: > "$out/inc/sdkconfig.h"

flags="-O1 -g -std=gnu17 -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -Wno-unused-function \
 -Wno-missing-field-initializers -Wno-maybe-uninitialized -fno-strict-aliasing -DTOWER_HOST=1 -DCONFIG_USE_SYSTEM_HEAP -DCONFIG_LTE_CELL_DL_MHZ=${DL_MHZ:-2140} \
 -DCONFIG_LTE_CELL_UL_MHZ=$((${DL_MHZ:-2140} - 190)) \
 -DCONFIG_LTE_BOARD_XTAL_PPB=1 -DCONFIG_LTE_BOARD_PRACH_BIAS_HZ=0 -DCONFIG_LTE_BOARD_PUSCH_BIAS_HZ=0 \
 -I$here/sim_inc -I$out/inc -I$modem/lte_ue -I$modem/lte_ue/include -I$modem/phy10 -I$common/lte_phy \
 -I$common/lte_phy/include -I$common/esp_sdr/include -I$common/sdr_os/include -I$common/lte_sec/include \
 -I$tower/core -I$tower/enb -I$tower/enb/m4 -I$uicc/include -I$ss"
srcs="$here/$sim.c"
if [ "$sim" = mhz20_sim ]; then
	scan=$repo/apps/cell_scan/main
	flags="$flags -DTOWER_HOST=1 -DS3_LTE_RLC_SDU_BYTES=1536 -DS3_LTE_RLC_HOLD_BYTES=192 -DCONFIG_LTE_CELL_20MHZ=1 -UCONFIG_LTE_BOARD_XTAL_PPB -DCONFIG_LTE_BOARD_XTAL_PPB=0 -I$scan -I$modem/lte20 \
	 -I$modem/lte20/include -I$common/board_xtal/include"
	link=-Wl,--unresolved-symbols=ignore-all,--wrap=s3_softsim_ded	# the 10 MHz decoders: linked, never called
	srcs="$srcs $modem/lte_ue/lte_ue_20.c $scan/pss.c $scan/sss.c $scan/synth.c $modem/lte20/lte20_rx.c $modem/lte20/lte20_ul.c"
fi
for f in access api session setup; do srcs="$srcs $modem/lte_ue/lte_ue_$f.c"; done
for f in attach dl nas up; do srcs="$srcs $modem/lte_ue/s3_lte_$f.c"; done
srcs="$srcs $modem/lte_ue/s3_softsim.c $modem/lte_ue/s3_softsim_provision.c $modem/phy10/phy10.c $modem/phy10/phy10_ul.c \
 $modem/phy10/phy10_rach.c $modem/phy10/phy10_si.c $common/lte_phy/system_info.c $common/lte_phy/mac_pdu.c \
 $common/lte_sec/s3_lte_sec.c $tower/core/tower_conn.c $tower/core/tower_attach.c $tower/core/tower_core.c \
 $tower/core/tower_dl.c $tower/enb/enb_sib2.c $tower/enb/m4/enb_msg4.c $tower/enb/m4/enb_rar.c \
 $uicc/utils/ss_profile.c $ss/milenage/milenage.c $ss/milenage/milenage_usim.c $ss/crypto/aes-internal.c \
 $ss/crypto/aes-internal-enc.c"
# shellcheck disable=SC2086
${CC:-cc} $flags $srcs -ffunction-sections -Wl,--gc-sections,--wrap=s3_lte_eea2,--wrap=s3_lte_as_sec_clear,--wrap=s3_lte_srb1_session_start,--wrap=tower_conn_dl,--wrap=tower_conn_ul $link -lm -o "$out/$sim"
# shellcheck disable=SC2086
${CC:-cc} $flags -fsanitize=address,undefined $srcs -ffunction-sections -Wl,--gc-sections,--wrap=s3_lte_eea2,--wrap=s3_lte_as_sec_clear,--wrap=s3_lte_srb1_session_start,--wrap=tower_conn_dl,--wrap=tower_conn_ul $link -lm -o "$out/${sim}_asan"
"$out/$sim" "$@"
"$out/${sim}_asan" 3 > /dev/null 2> "$out/${sim}_asan.log" || true
[ ! -s "$out/${sim}_asan.log" ] || { head -20 "$out/${sim}_asan.log"; exit 1; }
echo "ASan/UBSan clean"
