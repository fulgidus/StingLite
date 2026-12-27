#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh: the tests of nr_l3 on a PC, plain C under ASan/UBSan. Outside judges: Python's crypto (keys, NAS security) and tshark (every
# block of the logged sign-ins: MAC, RLC, PDCP with integrity and ciphering, RRC, NAS, IP). Exit nonzero on any failure.
set -eu
here=$(cd "$(dirname "$0")" && pwd); repo=$(cd "$here/../../../.." && pwd); l3=$here/..; core=$repo/components/tower/core; ue=$repo/components/modem/lte_ue
sec=$repo/components/common/lte_sec; uicc=$repo/third_party/onomondo-uicc; ss=$uicc/src/softsim; out=${OUT:-$here/build}; mkdir -p "$out"; cd "$out"
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -fno-strict-aliasing -fsanitize=address,undefined -fno-sanitize-recover=all -D_GNU_SOURCE
 -DCONFIG_USE_SYSTEM_HEAP -I$l3/include -I$sec/include -I$repo/components/common/lte_phy -I$repo/components/common/nr/include -I$ue -I$core -I$uicc/include -I$ss"
aes="$ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c"; crypt="$l3/nr_sec.c $sec/s3_lte_sec.c $aes"; small="-DNR_SDU_BYTES=288 -DNR_RX_BYTES=1024 -DNR_TX_BYTES=1024"
rc=0; step() { echo; echo "=== $1"; shift; "$@" || { echo "FAILED"; rc=1; }; }
# shellcheck disable=SC2086
{
cc $flags "$here/key_test.c" $crypt -o key_test
cc $flags "$here/rrc_test.c" "$l3/nr_rrc.c" -o rrc_test
cc $flags "$here/link_test.c" "$l3/nr_link.c" "$l3/nr_rrc.c" $crypt -o link_test
cc $flags $small "$here/link_test.c" "$l3/nr_link.c" "$l3/nr_rrc.c" $crypt -o link_test_small
cc $flags -DNR_SDU_BYTES=288 -DNR_RX_BYTES=1152 -DNR_TX_BYTES=1024 "$here/link_test.c" "$l3/nr_link.c" "$l3/nr_rrc.c" $crypt -o link_test_two
all="$here/cell_test.c $l3/nr_call.c $l3/nr_ue.c $l3/nr_core.c $l3/nr_nas.c $l3/nr_rrc.c $l3/nr_link.c $crypt $core/tower_attach.c $core/tower_core.c $core/tower_dl.c $ue/s3_softsim.c $ue/s3_lte_dl.c
 $uicc/utils/ss_profile.c $ss/milenage/milenage.c $ss/milenage/milenage_usim.c"
cc $flags -DNR_SDU_BYTES=288 -DNR_RX_BYTES=1152 -DNR_TX_BYTES=1024 $all -o cell_test
host="-DTOWER_HOST=1 -DS3_LTE_RLC_SDU_BYTES=876 -DS3_LTE_RLC_HOLD_BYTES=192 -DNR_SDU_BYTES=912 -DNR_TX_BYTES=1456"	# as in the 5G cell's lab build
cc $flags $host -DNR_RX_BYTES=1456 $all -o internet_test
cc $flags $host -DNR_RX_BYTES=2400 $all -o ims_test
}
./key_test 2000 > keys.txt
step "keys (Python)" python3 -I "$here/key_check.py" < keys.txt
step "RRC, written and read" sh -c './rrc_test > rrc.txt'
step "layer 2, phone's buffers" ./link_test
step "layer 2, cell's buffers" ./link_test_small
step "layer 2, two data bearers in the smallest store for them" ./link_test_two
step "phones and cell" ./cell_test
step "the internet's packets, the smallest buffers for them" ./internet_test
step "... and with the session for calls" ./ims_test
command -v tshark > /dev/null && command -v text2pcap > /dev/null || { echo "NOTE: no tshark, no outside judge for the messages"; exit $rc; }
bad='malformed\|dissector bug\|Severity level: Error\|Severity level: Warn\|Status: Bad\|Extraneous\|Not decoded\|Unknown.*IE'
dissect() { # run, options...
	run=$1; shift; keys=; [ -f "run_$run.keys" ] && keys="\"1\",$(cut -d, -f2- "run_$run.keys")"
	tshark -r "run_$run.pcap" --enable-heuristic mac_nr_udp ${keys:+-o "uat:pdcp_nr_ue_keys:$keys"} -o "mac-nr.lcid_to_drb_mapping_source:From configuration protocol" \
		-o "rlc-nr.call_pdcp_for_dl_drb:Use signalled value" \
		-o pdcp-nr.decipher_userplane:TRUE -o ip.check_checksum:TRUE -o udp.check_checksum:TRUE "$@" 2>> tshark.err || true
}
look() { # run, nea, counts up and down, strings...
	run=$1; nea=$2; up=$3; down=$4; shift 4
	text2pcap -q -u 1000,9999 "run_$run.txt" "run_$run.pcap" 2> /dev/null
	dissect "$run" -V > "run_$run.tshark"
	# The RRC SecurityModeCommand comes before tshark knows the algorithm (calculated 00000000): its MAC-I in a second pass.
	macs=$(grep -c 'MAC: 0x.*Matches' "run_$run.tshark" || true)
	wrong=$(grep 'MAC: 0x.*but calculated' "run_$run.tshark" | grep -vc 'calculated 00000000' || true)
	first=$(sed -n 's/.*MAC: 0x\([0-9a-f]*\) (but calculated 00000000.*/\1/p' "run_$run.tshark")
	[ -z "$first" ] || dissect "$run" -V -o "pdcp-nr.default_integrity_algorithm:NIA2 (AES)" | grep -q "MAC: 0x$first \[Matches" || { echo "  $run: SecurityModeCommand MAC-I"; rc=1; }
	[ "$wrong" = 0 ] || { echo "  $run: $wrong MAC-I wrong"; rc=1; }
	if grep -v 'MAC-I Digest wrong - calculated 00000000' "run_$run.tshark" | grep -i 'malformed\|dissector bug\|Extraneous\|Status: Bad\|Digest wrong'; then rc=1; fi
	if [ "$nea" != - ]; then
		dissect "$run" -T fields -e mac-nr.direction -e nr-rrc.dedicatedNAS_Message -e nr-rrc.DedicatedNAS_Message | awk 'NF == 3 { print $1, $3 } NF > 1 { print $1, $2 }' |
			python3 -I "$here/nas_check.py" "run_$run.kamf" "run_$run.keys" "$nea" "$up" "$down" "nas_$run.txt" || { rc=1; return; }
		cut -d' ' -f1,3- "nas_$run.txt" > "nas_$run.hex"
		text2pcap -q -l 147 "nas_$run.hex" "nas_$run.pcap" 2> /dev/null
		# Uplink packets have an SDAP header, which this tshark does not know: opened by the script, then read as IP.
		dissect "$run" -o "rlc-nr.call_pdcp_for_ul_drb:Use signalled value" -o pdcp-nr.decipher_userplane:FALSE -o pdcp-nr.show_user_plane_as_ip:FALSE -T fields -e mac-nr.direction -e pdcp-nr.plane -e pdcp-nr.seq-num -e pdcp-nr.bearer-id -e pdcp-nr.user-data |
			python3 -I "$here/nas_check.py" up "run_$run.keys" "$nea" "up_$run.hex" || rc=1
		text2pcap -q -l 101 "up_$run.hex" "up_$run.pcap" 2> /dev/null
		tshark -r "up_$run.pcap" -o ip.check_checksum:TRUE -o udp.check_checksum:TRUE -V > "up_$run.tshark" 2>> tshark.err
		if grep -i 'malformed\|status: Bad\|Level: Error' "up_$run.tshark"; then echo "  $run: remarks on uplink packets"; rc=1; fi
		tshark -r "nas_$run.pcap" -o 'uat:user_dlts:"User 0 (DLT=147)","nas-5gs","0","","0",""' -V > "nas_$run.tshark" 2>> tshark.err
		if grep -i "$bad" "nas_$run.tshark"; then echo "  $run: remarks on NAS"; rc=1; fi
		cat "nas_$run.tshark" "up_$run.tshark" >> "run_$run.tshark"
	fi
	for want in "$@"; do grep -q -- "$want" "run_$run.tshark" || { echo "  $run: '$want' missing"; rc=1; }; done
	echo "  $run: $(tshark -r "run_$run.pcap" 2> /dev/null | wc -l) blocks read, $macs MAC-I right, $# texts found"
}
echo; echo "=== the silent call server's TCP (tshark)"
text2pcap -q -l 101 ims_tcp.hex ims_tcp.pcap 2> /dev/null
tshark -r ims_tcp.pcap -o ip.check_checksum:TRUE -o tcp.check_checksum:TRUE -V > ims_tcp.txt 2>> tshark.err
[ "$(grep -c 'Checksum Status: Good' ims_tcp.txt)" = 10 ] && ! grep -iE 'malformed|status: Bad|retransmission|out-of-order|unseen|previous segment' ims_tcp.txt && echo "  10 packets, nothing to remark" || { echo "  FAIL"; rc=1; }
echo; echo "=== every block and every deciphered NAS message (tshark)"
for v in "nea2 2" "nea0 0"; do
	# shellcheck disable=SC2086
	set -- $v
	look "$1" "$2" 0 0 'Registration request (0x41)' 'Authentication request (0x56)' 'Authentication response (0x57)' 'Security mode command (0x5d)' 'Security mode complete (0x5e)' \
		'Registration accept (0x42)' 'Registration complete (0x43)' 'PDU session establishment request (0xc1)' 'PDU session establishment accept (0xc2)' 'UL NAS transport (0x67)' \
		'PDU address information: 10.45.0.2' 'DNS Server IPv4 Address (0x000d)' 'IPv4 Link MTU' 'Echo (ping) reply' 'Echo (ping) request' 'Transaction ID: 0xabcd' 'tower.lab: type A, class IN, addr 10.45.0.1' \
		'Destination unreachable' 'Hello from the phone' 'rrcReconfigurationComplete' 'rrcRelease'
	look "$1_back" "$2" $(cat "run_$1_back.counts") 'ng-5G-S-TMSI: ' 'establishmentCause: mt-Access' 'Service type: Mobile terminated services (2)' 'Service accept (0x4e)' 'Wake up' 'Echo (ping) reply'
done
rm -f run_refused.keys
look refused - 0 0 'Registration reject (0x44)' 'PLMN not allowed' 'Authentication reject (0x58)' 'Authentication failure (0x59)' 'N1 mode not allowed' 'GPRS Timer: 1 min' 'GPRS Timer: 12 min' 'redirectedCarrierInfo: eutra'
echo; [ $rc = 0 ] && echo "NR_L3 TESTS PASS" || echo "NR_L3 TESTS FAILED"
exit $rc
