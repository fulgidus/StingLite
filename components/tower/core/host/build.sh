#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# build.sh run: the host tests of the tower's core (components/tower/core) against the UE's SoftSIM and the phone's side, plain and
# under ASan/UBSan. If tshark is present, it decodes the first messages independently. Exit nonzero on any failed check.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
. "$here/common.sh"
run_test core_test

decode() { # file, DLT, dissector, expected strings...: the messages of file.txt through tshark
	f=$out/$1; dlt=$2; dissector=$3; shift 3
	text2pcap -q -l "$dlt" "$f.txt" "$f.pcap" 2>/dev/null
	tshark -r "$f.pcap" -V -o "uat:user_dlts:\"User $((dlt - 147)) (DLT=$dlt)\",\"$dissector\",\"0\",\"\",\"0\",\"\"" > "$f.tshark" 2>&1 || true
	for want in "$@"; do grep -qi -- "$want" "$f.tshark" || { echo "  tshark: $dissector '$want' missing"; rc=1; }; done
	if grep -i 'Malformed\|Expert Info (Error' "$f.tshark"; then echo "  tshark: $dissector malformed"; rc=1; fi
	echo "  tshark: $dissector: $# texts looked for"
}
if command -v text2pcap >/dev/null && command -v tshark >/dev/null; then
	echo; echo "=== independent decode (tshark) ==="
	decode auth_request 148 nas-eps "Authentication request" "Authentication Parameter RAND" "Authentication Parameter AUTN"
	# The DL-DCCH DLInformationTransfer carrying it, through the ASN.1 UPER + nas-eps dissectors.
	decode dl_dcch 149 lte_rrc.dl_dcch "dlInformationTransfer" "dedicatedInfoNAS" "Authentication request"
	# The UL-DCCH RRCConnectionSetupComplete with registeredMME (the GUTI frame our reader must skip past).
	decode ul_dcch_regmme 150 lte_rrc.ul_dcch "rrcConnectionSetupComplete" "registeredMME" "dedicatedInfoNAS" "Attach request"
else
	echo; echo "  NOTE: tshark/text2pcap not installed: Authentication Request checked against the UE field layout only"
fi
if python3 -I -c 'import cryptography' 2>/dev/null; then
	echo; echo "=== K_ASME on PLMN 999-70 (Python: OpenSSL AES, hashlib) ==="
	python3 -I "$here/kasme_check.py" "$out/kasme_99970.txt" || rc=1
fi
"$here/attach_test.sh" || rc=1	# tower_attach: the attach after authentication

# tower_conn: the whole connection against the phone side over the tower's subframe-5 schedule, with lost blocks.
# shellcheck disable=SC2086
run_test conn_test $sizes "$core/tower_conn.c" $phone
exit $rc
