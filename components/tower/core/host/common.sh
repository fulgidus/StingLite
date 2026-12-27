# SPDX-License-Identifier: AGPL-3.0-or-later
# What the tests of this folder share (sourced; $here is set): paths, flags, sources; built plain and under ASan/UBSan.
repo=$(cd "$here/../../../.." && pwd)
core=$here/..
ue=$repo/components/modem/lte_ue
sec=$repo/components/common/lte_sec
uicc=$repo/third_party/onomondo-uicc
ss=$uicc/src/softsim
out=$here/build
mkdir -p "$out"
sizes=$(sed -n 's/^target_compile_definitions(.* PUBLIC \(.*\) \(.*\))$/-D\1 -D\2/p' "$core/CMakeLists.txt")	# As in the firmware
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -Wno-unused-function -fno-strict-aliasing \
 -DCONFIG_USE_SYSTEM_HEAP -DS3_LTE_NAS_APN=\"phone\" -I$here -I$core -I$ue -I$sec/include -I$uicc/include -I$ss -I$ss/milenage -I$ss/crypto"
srcs="$core/tower_core.c $core/tower_dl.c $sec/s3_lte_sec.c $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c \
 $ss/milenage/milenage.c $ss/milenage/milenage_usim.c"
phone="$core/tower_attach.c $ue/s3_lte_attach.c $ue/s3_lte_dl.c $ue/s3_lte_nas.c $ue/s3_lte_up.c $ue/s3_softsim.c $uicc/utils/ss_profile.c"
rc=0
run_test() { # name, more sources and flags: builds and runs $here/name.c both ways; rc=1 on a failure
	name=$1; shift
	# shellcheck disable=SC2086
	${CC:-cc} $flags "$here/$name.c" "$@" $srcs -o "$out/$name"
	# shellcheck disable=SC2086
	${CC:-cc} $flags -fsanitize=address,undefined -fno-sanitize-recover=all "$here/$name.c" "$@" $srcs -o "$out/${name}_asan"
	echo; echo "=== $name ==="
	(cd "$out" && "./$name") || rc=1
	if (cd "$out" && "./${name}_asan" > "$name.asan.log" 2>&1); then echo "ASan/UBSan clean"; else tail -20 "$out/$name.asan.log"; rc=1; fi
}
