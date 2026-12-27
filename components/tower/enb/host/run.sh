#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# The host tests of components/tower/enb (plain cc on x86 Linux; nothing here is built for the S3 or transmits).
#   run.sh            all of them, a line each; exit nonzero on any failure
#   run.sh name...    only these (the names below: dl, msg4, ...), with their output
# Every source is compiled once per kind of build into a library, build/<kind>; a test is linked with what it needs of it:
#   o2    as the firmware, x86-64          m32   32-bit: the decoder's memory and arena as on the S3
#   asan  ASan and UBSan                   pie   32-bit with both: the S3's PIE kernels run in the interpreter pie/host/pie_emu.c
set -eu
here=$(cd "$(dirname "$0")" && pwd)
enb=$(cd "$here/.." && pwd)
m4=$enb/m4
repo=$(cd "$enb/../../.." && pwd)
phy=$repo/components/common/lte_phy
out=$here/build
CC=${CC:-cc}
common="-O2 -g -Wall -Wno-unused-function -Wno-format -fno-strict-aliasing -D_GNU_SOURCE \
 -include $repo/components/common/sdr_os/include/sdr_builtins.h -I$here/stub -I$here -I$enb -I$m4 -I$enb/proto_stream \
 -I$enb/pie -I$enb/pie/host -I$m4/host -I$phy -I$phy/include -I$repo/components/common/esp_sdr/include \
 -I$repo/components/common/sdr_os/include -I$repo/apps/cell_scan/main \
 -I$repo/components/modem/phy10 -I$out"
srcs="$here/rx_host.c $here/host_stubs.c $repo/apps/cell_scan/main/sib1.c $repo/components/modem/phy10/prach_gen.c \
 $m4/host/enb_ctrl_resamp_ref.c $m4/host/enb_pusch_pie_ref.c"
for f in frame pbch grid sib1 sib2 beacon pbch_live fill ctrl; do srcs="$srcs $enb/enb_$f.c"; done
for f in prach rar pusch msg4; do srcs="$srcs $m4/enb_$f.c"; done
for f in cell_regs dft_pruned vecstub sequence crc cbsegm tc_interl_lte rm_turbo ra turbo turbo_ref lte_tables \
	 system_info mac_pdu zc_sequence ul_precode symbol_stream pucch1a; do srcs="$srcs $phy/$f.c"; done

kind() {   # the flags of a kind of build. The x86-64 turbo decoder's struct is 9 KB larger than the S3's: a larger arena
	case $1 in
	o2) echo "-DPUSCH_ARENA_BYTES=36864" ;;
	asan) echo "-DPUSCH_ARENA_BYTES=36864 -fsanitize=address,undefined -fno-sanitize-recover=all" ;;
	m32) echo "-m32 -msse2 -mfpmath=sse" ;;
	pie) echo "-DPUSCH_ARENA_BYTES=36864 -m32 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-sanitize=shift-base" ;;
	esac
}
lib() {
	[ ! -f "$out/$1/lib.a" ] || return 0
	mkdir -p "$out/$1"
	for f in $srcs; do
		case $f in
		*/enb_pusch.c | */enb_msg4.c | */enb_ctrl.c) x="-Wextra -Werror -Wdouble-promotion" ;;
		*/enb_pbch_live.c) x="-fno-sanitize=shift-base" ;;	# It shifts negative samples left
		*) x= ;;
		esac
		echo "$common $(kind "$1") $x -c $f -o $out/$1/$(basename "$f" .c).o"
	done | xargs -P "$(nproc)" -L 1 "$CC"
	ar rcs "$out/$1/lib.a" "$out/$1"/*.o
}
want="$*"
rm -rf "$out"
mkdir -p "$out"
printf '#ifndef DRAM_ATTR\n#define DRAM_ATTR\n#endif\n' > "$out/esp_attr.h"	# For ul_precode.c
t() {   # name, kind, the program's arguments, then its source and any other cc arguments. In the background
	name=$1 k=$2 args=$3 log=$out/$1.$2.log
	shift 3
	case " $want " in "  " | *" $name "*) ;; *) return 0 ;; esac
	lib "$k"
	# shellcheck disable=SC2046,SC2086
	{
		if { $CC $(kind "$k") "$@" $common "$out/$k/lib.a" -lm -o "$out/$name.$k" && "$out/$name.$k" $args; } > "$log" 2>&1; then
			echo "PASS $name $k"
		else echo "FAIL $name $k: $log"; fi | tee -a "$out/results"
	} &
}

t dl m32 "" "$here/dl_test.c"
t sib2 o2 "" "$enb/enb_sib2_test.c"
t tpc asan "" "$m4/host/tpc_test.c"
t stream o2 "" -Wl,-z,muldefs -I"$enb/proto_stream/host" "$enb/proto_stream/host/host_stream_test.c"
t prach o2 "" "$here/m4_prach_test.c"
t prach_synth o2 "" "$m4/host/prach_synth_test.c"
export NCAP=100
t prach_synth asan "" "$m4/host/prach_synth_test.c"
t rar o2 "" "$m4/host/rar_decode_test.c"
t rar asan "" "$m4/host/rar_decode_test.c"
t rar_overflow asan overflow "$m4/host/rar_decode_test.c"
t pusch o2 "" "$m4/host/pusch_test.c"
t pusch asan quick "$m4/host/pusch_test.c"
t msg4 o2 "" "$m4/host/msg4_test.c"
t msg4 asan quick "$m4/host/msg4_test.c"
t ctrl o2 "" "$m4/host/ctrl_test.c"
export ASAN_OPTIONS=detect_leaks=0	# Not on 32-bit
cat "$m4/enb_pusch_pie.S" "$phy/turbo_pie.S" > "$out/pusch_pie.S"
t pusch pie quick -DPIE_S="\"$out/pusch_pie.S\"" "$m4/host/pusch_test.c" "$m4/host/pusch_pie_check.c" "$enb/pie/host/pie_emu.c"
t ctrl pie "" -DPIE_S="\"$enb/enb_ctrl_pie.S\"" "$m4/host/ctrl_test.c" "$enb/pie/host/pie_emu.c"
cc -E -P "$phy/fft_sc16.S" | tr ";" "\n" > "$out/fft_sc16.S"
t fft o2 "" "$here/fft_test.c"
t fft pie "" -DPIE_S="\"$out/fft_sc16.S\"" "$here/fft_test.c" "$enb/pie/host/pie_emu.c"
t pie pie "$enb/pie/enb_pie.S" "$enb/pie/host/pie_host_test.c" "$enb/pie/host/pie_emu.c" "$enb/pie/enb_pie.c"
xcc=$(ls ~/.espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32s3-elf-gcc 2>/dev/null | tail -1 || true)
wait
[ -z "$want" ] || for f in "$out"/*.log; do cat "$f"; done
fail=0
! grep -q FAIL "$out/results" || fail=1
[ -z "$xcc" ] || "$xcc" -c "$enb/pie/enb_pie.S" -o "$out/enb_pie.o" || { echo "FAIL enb_pie.S with the S3's assembler"; fail=1; }

# What msg4 printed through Wireshark, which shares no code with us: every Msg4 PDU as mac-lte-framed (FDD, downlink,
# C-RNTI 0x0100), whose CCCH goes to lte-rrc; SIB1 with the PLMN digits of two cards.
dissect() {   # name, DLT, protocol: name.txt -> name.tshark
	text2pcap -q -l "$2" "$out/$1.txt" "$out/$1.pcap" 2>/dev/null
	tshark -r "$out/$1.pcap" -V -o "uat:user_dlts:\"User $(($2 - 147)) (DLT=$2)\",\"$3\",\"0\",\"\",\"0\",\"\"" > "$out/$1.tshark" 2>&1
	! grep 'Malformed\|Expert Info (Error' "$out/$1.tshark" || { echo "FAIL $1: malformed"; fail=1; }
}
log=$out/msg4.o2.log
if grep -q '^MSG4: PASS' "$log" 2>/dev/null && command -v text2pcap >/dev/null && command -v tshark >/dev/null; then
	sed -n 's/.*pdu: //p' "$log" | sed 's/../& /g; s/^/0000 01 01 03 02 01 00 01 /' > "$out/msg4.txt"
	dissect msg4 147 mac-lte-framed
	n=$(grep -c . "$out/msg4.txt" || true)
	for want in 'c1: rrcConnectionSetup-r8' 'rrc-TransactionIdentifier: 2' 'srb-Identity: 1' 'rlc-Config: defaultValue' \
		'logicalChannelConfig: defaultValue' 'mac-MainConfig: defaultValue' 'sr-PUCCH-ResourceIndex: 11' \
		'sr-ConfigIndex: 6' 'dsr-TransMax: n64' "UE Contention Resolution Identity: $(sed -n 's/^msg3 ccch: //p' "$log")"; do
		[ "$n" -gt 0 ] && [ "$(grep -c -- "$want" "$out/msg4.tshark")" = "$n" ] || { echo "FAIL tshark: '$want' not in all $n PDUs"; fail=1; }
	done
	for p in 001-01 999-70; do
		sed -n "s/^sib1 $p: //p" "$log" | sed 's/../& /g; s/^/0000 /' > "$out/sib1.txt"
		dissect sib1 148 lte-rrc.bcch.dl.sch
		got=$(grep -o 'MCC-MNC-Digit: [0-9]' "$out/sib1.tshark" | tr -dc 0-9)
		[ "$got" = "$(echo $p | tr -d -)" ] && grep -q systemInformationBlockType1 "$out/sib1.tshark" ||
			{ echo "FAIL tshark: SIB1 for $p reads '$got'"; fail=1; }
	done
	echo "tshark: $n Msg4 PDUs, 2 SIB1 decoded"
elif [ -f "$log" ]; then
	echo "NOTE no tshark check of Msg4 and SIB1"
fi
[ $fail = 0 ] && echo "ALL TESTS PASS" || echo "SOME FAILED"
exit $fail
