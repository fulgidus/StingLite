#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host peer test of components/tower/core (the tower network-side EMM) against the UE SoftSIM's real
# USIM Milenage (onomondo milenage_usim). Plain cc on x86 Linux; also an ASan/UBSan build. If tshark
# is present, the Authentication Request is decoded independently with the nas-eps dissector.
#   build.sh         build
#   build.sh run     build, then run (exit nonzero on any failed check)
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
core=$here/..                                  # components/tower/core
sec=$repo/components/common/lte_sec
uicc=$repo/third_party/onomondo-uicc
ss=$uicc/src/softsim
out=$here/build
mkdir -p "$out"
CC=${CC:-cc}

inc="-I$core -I$sec/include -I$ss -I$ss/milenage -I$ss/crypto -I$uicc/include"
common="-O2 -g -Wall -Wextra -Wno-unused-parameter -fno-strict-aliasing -DCONFIG_USE_SYSTEM_HEAP $inc"
srcs="$here/core_test.c $core/tower_core.c $core/tower_dl.c $sec/s3_lte_sec.c \
 $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c \
 $ss/milenage/milenage.c $ss/milenage/milenage_usim.c"

# shellcheck disable=SC2086
$CC $common $srcs -o "$out/core_test"
# shellcheck disable=SC2086
$CC $common -fsanitize=address,undefined -fno-sanitize-recover=all $srcs -o "$out/core_test_asan"

echo "built into $out/"
[ "${1:-}" = run ] || exit 0

rc=0
echo; echo "=== core_test (peer against the UE USIM) ==="; (cd "$out" && "$out/core_test") || rc=1
echo; echo "=== core_test under ASan/UBSan ==="; (cd "$out" && "$out/core_test_asan") >/dev/null && echo "ASan clean" || { echo "ASan/UBSan error"; rc=1; }

if command -v text2pcap >/dev/null && command -v tshark >/dev/null && [ -f "$out/auth_request.txt" ]; then
	echo; echo "=== Authentication Request independent decode (tshark nas-eps) ==="
	text2pcap -q -l 148 "$out/auth_request.txt" "$out/auth_request.pcap" 2>/dev/null
	tshark -r "$out/auth_request.pcap" -V \
		-o 'uat:user_dlts:"User 1 (DLT=148)","nas-eps","0","","0",""' \
		> "$out/auth_request.tshark" 2>&1 || true
	for want in "Authentication request" "Authentication Parameter RAND" "Authentication Parameter AUTN"; do
		[ "$(grep -ic -- "$want" "$out/auth_request.tshark")" -ge 1 ] || { echo "  tshark: '$want' missing"; rc=1; }
	done
	if grep -qi 'Malformed\|Expert Info (Error' "$out/auth_request.tshark"; then echo "  tshark: malformed"; rc=1; fi
	grep -i -m1 "Authentication request" "$out/auth_request.tshark" | sed 's/^ */  tshark: /'

	# The DL-DCCH DLInformationTransfer carrying it, through the ASN.1 UPER + nas-eps dissectors.
	text2pcap -q -l 149 "$out/dl_dcch.txt" "$out/dl_dcch.pcap" 2>/dev/null
	tshark -r "$out/dl_dcch.pcap" -V \
		-o 'uat:user_dlts:"User 2 (DLT=149)","lte_rrc.dl_dcch","0","","0",""' \
		> "$out/dl_dcch.tshark" 2>&1 || true
	for want in "dlInformationTransfer" "dedicatedInfoNAS" "Authentication request"; do
		[ "$(grep -ic -- "$want" "$out/dl_dcch.tshark")" -ge 1 ] || { echo "  tshark: DL-DCCH '$want' missing"; rc=1; }
	done
	if grep -qi 'Malformed\|Expert Info (Error' "$out/dl_dcch.tshark"; then echo "  tshark: DL-DCCH malformed"; rc=1; fi
	[ "$rc" = 0 ] && echo "  tshark: DLInformationTransfer -> dedicatedInfoNAS -> Authentication request decoded"

	# The UL-DCCH RRCConnectionSetupComplete with registeredMME (the GUTI frame our reader must skip past).
	if [ -f "$out/ul_dcch_regmme.txt" ]; then
		text2pcap -q -l 150 "$out/ul_dcch_regmme.txt" "$out/ul_dcch_regmme.pcap" 2>/dev/null
		tshark -r "$out/ul_dcch_regmme.pcap" -V \
			-o 'uat:user_dlts:"User 3 (DLT=150)","lte_rrc.ul_dcch","0","","0",""' \
			> "$out/ul_dcch_regmme.tshark" 2>&1 || true
		for want in "rrcConnectionSetupComplete" "registeredMME" "dedicatedInfoNAS" "Attach request"; do
			[ "$(grep -ic -- "$want" "$out/ul_dcch_regmme.tshark")" -ge 1 ] || { echo "  tshark: UL-DCCH '$want' missing"; rc=1; }
		done
		if grep -qi 'Malformed\|Expert Info (Error' "$out/ul_dcch_regmme.tshark"; then echo "  tshark: UL-DCCH malformed"; rc=1; fi
		[ "$rc" = 0 ] && echo "  tshark: RRCConnectionSetupComplete + registeredMME -> dedicatedInfoNAS -> Attach request decoded"
	fi
else
	echo; echo "  NOTE: tshark/text2pcap not installed: Authentication Request checked against the UE field layout only"
fi
if python3 -I -c 'import cryptography' 2>/dev/null; then
	echo; echo "=== K_ASME on PLMN 999-70 (Python: OpenSSL AES, hashlib) ==="
	python3 -I "$here/kasme_check.py" "$out/kasme_99970.txt" || rc=1
fi
"$here/attach_test.sh" || rc=1	# tower_attach: the attach after authentication

# tower_conn: the whole connection against the phone side over the tower's subframe-5 schedule, with lost blocks.
ue=$repo/components/modem/lte_ue
sizes=$(sed -n 's/^target_compile_definitions(.* PUBLIC \(.*\) \(.*\))$/-D\1 -D\2/p' "$here/../CMakeLists.txt")	# As in the firmware
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -Wno-unused-function \
 -fno-strict-aliasing -DCONFIG_USE_SYSTEM_HEAP $sizes -I$core -I$ue -I$sec/include -I$uicc/include -I$ss"
srcs="$here/conn_test.c $core/tower_conn.c $core/tower_attach.c $core/tower_core.c $core/tower_dl.c $sec/s3_lte_sec.c \
 $ue/s3_lte_attach.c $ue/s3_lte_dl.c $ue/s3_lte_nas.c $ue/s3_lte_up.c $ue/s3_softsim.c $uicc/utils/ss_profile.c \
 $ss/milenage/milenage.c $ss/milenage/milenage_usim.c $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c"
# shellcheck disable=SC2086
$CC $flags $srcs -o "$out/conn_test"
# shellcheck disable=SC2086
$CC $flags -fsanitize=address,undefined -fno-sanitize-recover=all $srcs -o "$out/conn_test_asan"
echo; echo "=== conn_test (the whole connection over the air schedule) ==="; (cd "$out" && ./conn_test) || rc=1
(cd "$out" && ./conn_test_asan) >/dev/null 2>"$out/conn_asan.log" && echo "ASan/UBSan clean" || { tail -20 "$out/conn_asan.log"; rc=1; }
exit $rc
