#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host verification of components/common/lte_sec against published test vectors (sec_test.c). Plain cc on x86 Linux;
# links the real onomondo-uicc AES and MILENAGE (the same the chip uses). Also an ASan/UBSan build.
#   build.sh         build
#   build.sh run     build, then run (exit nonzero on any failed vector)
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
sec=$here/..                                   # components/common/lte_sec
uicc=$repo/third_party/onomondo-uicc
ss=$uicc/src/softsim
out=$here/build
mkdir -p "$out"
CC=${CC:-cc}

inc="-I$sec/include -I$ss -I$ss/milenage -I$ss/crypto -I$uicc/include"
# CONFIG_USE_SYSTEM_HEAP: the uicc AES allocator is the C library heap (as the chip build sets it).
common="-O2 -g -Wall -Wextra -Wno-unused-parameter -fno-strict-aliasing -DCONFIG_USE_SYSTEM_HEAP $inc"
srcs="$here/sec_test.c $sec/s3_lte_sec.c \
 $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c \
 $ss/milenage/milenage.c"

# shellcheck disable=SC2086
$CC $common $srcs -o "$out/sec_test"
# shellcheck disable=SC2086
$CC $common -fsanitize=address,undefined -fno-sanitize-recover=all $srcs -o "$out/sec_test_asan"

echo "built into $out/"
[ "${1:-}" = run ] || exit 0

rc=0
echo; echo "=== sec_test (published vectors) ==="; "$out/sec_test" || rc=1
echo; echo "=== sec_test under ASan/UBSan ==="; "$out/sec_test_asan" >/dev/null && echo "ASan clean" || { echo "ASan/UBSan error"; rc=1; }
exit $rc
