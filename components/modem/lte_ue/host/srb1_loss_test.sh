#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host test of the SRB1 uplink's RLC repair and the repeated Authentication Request (srb1_loss_test.c), plain and
# under ASan/UBSan. The tower's HSS (components/tower/core) makes the authentication vectors. Exit nonzero on failure.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
ue=$repo/components/modem/lte_ue
sec=$repo/components/common/lte_sec
tower=$repo/components/tower/core
uicc=$repo/third_party/onomondo-uicc
ss=$uicc/src/softsim
out=${OUT:-$here/build}
mkdir -p "$out"

flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -fno-strict-aliasing \
 -DCONFIG_USE_SYSTEM_HEAP -I$tower -I$ue -I$sec/include -I$uicc/include -I$ss"
srcs="$here/srb1_loss_test.c $tower/tower_core.c $tower/tower_dl.c $sec/s3_lte_sec.c $ue/s3_lte_attach.c \
 $ue/s3_lte_dl.c $ue/s3_lte_nas.c $ue/s3_lte_up.c $ue/s3_softsim.c $uicc/utils/ss_profile.c \
 $ss/milenage/milenage.c $ss/milenage/milenage_usim.c $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c"
# shellcheck disable=SC2086
${CC:-cc} $flags $srcs -o "$out/srb1_loss_test"
# shellcheck disable=SC2086
${CC:-cc} $flags -fsanitize=address,undefined -fno-sanitize-recover=all $srcs -o "$out/srb1_loss_test_asan"
"$out/srb1_loss_test"
"$out/srb1_loss_test_asan" > "$out/asan.log" 2>&1 || { tail -20 "$out/asan.log"; exit 1; }
echo "ASan/UBSan clean"
