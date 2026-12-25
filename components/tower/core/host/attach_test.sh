#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host test of tower_attach against the phone side (components/modem/lte_ue), plain and under ASan/UBSan, then
# every MAC PDU of the logged runs through tshark: MAC, RLC reassembly, PDCP (it checks the MAC-I and deciphers
# with the derived test keys), RRC and NAS, none of it our code. nas_check.py then checks the NAS MACs, COUNTs and
# ciphering, which tshark does not. Exit nonzero on any failure.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
ue=$repo/components/modem/lte_ue
sec=$repo/components/common/lte_sec
uicc=$repo/third_party/onomondo-uicc
ss=$uicc/src/softsim
out=$here/build
mkdir -p "$out"

sizes=$(sed -n 's/^target_compile_definitions(.* PUBLIC \(.*\) \(.*\))$/-D\1 -D\2/p' "$here/../CMakeLists.txt")	# As in the firmware
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -fno-strict-aliasing \
 -DCONFIG_USE_SYSTEM_HEAP $sizes -DS3_LTE_NAS_APN=\"phone\" -I$here/.. -I$ue -I$sec/include -I$uicc/include -I$ss"
srcs="$here/attach_test.c $here/../tower_attach.c $here/../tower_core.c $here/../tower_dl.c $sec/s3_lte_sec.c \
 $ue/s3_lte_attach.c $ue/s3_lte_dl.c $ue/s3_lte_nas.c $ue/s3_lte_up.c $ue/s3_softsim.c $uicc/utils/ss_profile.c \
 $ss/milenage/milenage.c $ss/milenage/milenage_usim.c $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c"
# shellcheck disable=SC2086
${CC:-cc} $flags $srcs -o "$out/attach_test"
# shellcheck disable=SC2086
${CC:-cc} $flags -fsanitize=address,undefined -fno-sanitize-recover=all $srcs -o "$out/attach_test_asan"

rc=0
cd "$out"
echo; echo "=== attach_test (peer: the phone side) ==="; ./attach_test || rc=1
if ./attach_test_asan > attach_asan.log 2>&1; then echo "ASan/UBSan clean"; else tail -20 attach_asan.log; rc=1; fi

command -v tshark >/dev/null && command -v text2pcap >/dev/null || { echo "NOTE: no tshark, no independent decode"; exit $rc; }
echo; echo "=== independent decode (tshark) ==="
dissect() { # run, extra options...
	run=$1; shift
	keys=; [ -f "attach_$run.keys" ] && keys=$(cat "attach_$run.keys")
	tshark -r "attach_$run.pcap" -o 'uat:user_dlts:"User 0 (DLT=147)","mac-lte-framed","0","","0",""' \
		${keys:+-o "uat:pdcp_lte_ue_keys:$keys"} -o "mac-lte.lcid_to_drb_mapping_source:From configuration protocol" \
		-o pdcp-lte.decipher_userplane:TRUE -o ip.check_checksum:TRUE -o udp.check_checksum:TRUE -o tcp.check_checksum:TRUE "$@" 2>/dev/null || true
}
decode() { # run, expected strings...
	run=$1; shift
	text2pcap -q -l 147 "attach_$run.txt" "attach_$run.pcap" 2>/dev/null
	dissect "$run" -V > "attach_$run.tshark"
	for want in "$@"; do
		grep -q -- "$want" "attach_$run.tshark" || { echo "  $run: '$want' missing"; rc=1; }
	done
	# The RRC SecurityModeCommand is the first protected message: tshark only knows its algorithm afterwards, so
	# that one MAC-I (calculated 00000000) is checked in a second pass with EIA2 as the default.
	if grep -i 'malformed\|dissector bug\|Status: Bad' "attach_$run.tshark"; then rc=1; fi
	if grep 'MAC: 0x.*but calculated' "attach_$run.tshark" | grep -v 'calculated 00000000'; then rc=1; fi
	macs=$(grep -c 'MAC: 0x.*Matches' "attach_$run.tshark" || true)
	if [ -f "attach_$run.keys" ]; then
		first=$(sed -n 's/.*MAC: 0x\([0-9a-f]*\) (but calculated.*/\1/p' "attach_$run.tshark")
		dissect "$run" -V -o "pdcp-lte.default_integrity_algorithm:EIA2 (AES)" | grep -q "MAC: 0x$first \[Matches" ||
			{ echo "  $run: SecurityModeCommand MAC-I"; rc=1; }
		macs=$((macs + 1))
	fi
	echo "  $run: $(grep -c '^Frame' "attach_$run.tshark") MAC PDUs decoded, $# fields checked, $macs PDCP MAC-I right"
}
ip='Protocols in frame: .*pdcp-lte:ip'
decode eea0 'Message Type: Security mode command' 'Message Type: Security mode complete' 'integrityProtAlgorithm: eia2' \
	'securityModeComplete-r8' 'ESM information request' 'ESM information response' 'Attach accept' 'EPS only (1)' \
	'timer is deactivated' 'Activate default EPS bearer context request' 'QCI 9' 'APN: phone' 'PDN IPv4: 10.45.0.2' \
	'IPv4: 10.45.0.1' 'M-TMSI: 3221225473' 'srb-Identity: 2' 'drb-Identity: 1' 'eps-BearerIdentity: 5' \
	'logicalChannelIdentity: 3' 'maxRetxThreshold: t32' 'rrcConnectionReconfigurationComplete-r8' 'Attach complete' \
	'Activate default EPS bearer context accept' "$ip:udp:dns" "$ip:icmp" 'PDN connectivity reject' \
	'Cause: Missing or unknown APN (27)' 'timer is deactivated' 'Message Type: Tracking area update accept' 'TA updated' \
	'Combined TA/LA updated' 'CS service temporarily not available (39)' 'Message Type: Detach accept' 'rrcConnectionRelease-r8'
decode eea2 'cipheringAlgorithm: eea2' 'integrityProtAlgorithm: eia2' '128-EEA2 (2)' 'logicalChannelIdentity: 3' \
	'rrcConnectionReconfigurationComplete-r8' 'SRB:2' "$ip:udp:dns" "$ip:icmp" 'tower.lab: type A, class IN, addr 10.45.0.1' \
	'Reply code: No such name' '<Root>: type SOA' 'Minimum TTL: 600' '(Destination unreachable)' 'Code: 3 (Port unreachable)' \
	'Flags: 0x014 (RST, ACK)' 'Echo (ping) reply' 'Identifier (BE): 7'
decode p999 'Attach accept' 'Mobile Country Code (MCC): Private network (999)' 'Mobile Network Code (MNC): Unknown (70)' \
	'M-TMSI: 3221225473' 'Attach complete' "$ip:icmp"
decode modem 'PDN type IPv4 only allowed (50)' 'Attach result: Combined EPS/IMSI attach' 'APN: test.phone' 'Procedure transaction identity: 7' 'Attach complete'
decode second 'PDN IPv4: 10.45.0.3' 'M-TMSI: 3221225474' 'Attach complete'
decode caps '= UEA1: Supported' 'algorithm UIA1: Supported' 'algorithm GEA1: Supported'
decode reject 'Message Type: Attach reject' 'No Suitable Cells In tracking area (15)'
decode first 'Message Type: Service reject' 'Message Type: Tracking area update reject' \
	'UE identity cannot be derived by the network (9)' 'Message Type: Detach accept' 'rrcConnectionRelease-r8' \
	'releaseCause: other'

echo; echo "=== NAS MAC and ciphering (Python, OpenSSL) ==="
if python3 -I -c 'import cryptography' 2>/dev/null; then
	for run in eea0 eea2; do
		dissect "$run" -T fields -e mac-lte.direction -e lte-rrc.dedicatedInfoNAS -e lte-rrc.DedicatedInfoNAS |
			awk 'NF == 2' | python3 -I "$here/nas_check.py" "attach_$run.kasme" "attach_$run.keys" "$run" \
			dl:075d ul:075e dl:0201d9 ul:0201da dl:074201 ul:0743 ul:0209d011 dl:0209d11b3701e0 \
			ul:074810 dl:074900 ul:074812 dl:074901 ul:0209d011 ul:074810 dl:0209d11b3701e0 dl:074900 ul:074c10 dl:074e275b3e ul:074512 dl:0746 ul:0745 dl:0746 || rc=1
	done
else
	echo "NOTE: no Python 'cryptography', NAS MACs checked by the phone side only"
fi
[ $rc = 0 ] && echo "ATTACH TESTS PASS" || echo "ATTACH TESTS FAILED"
exit $rc
