#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh <folder with srsRAN 4G's source srsRAN_4G and its build b>: the cell's signals judged by srsRAN's NR code, on the PC.
set -eu
here=$(cd "$(dirname "$0")" && pwd); repo=$(cd "$here/../../../.." && pwd); phy=$repo/components/common/lte_phy; nr=$repo/components/common/nr; enb=$repo/components/tower/enb
S=$1/srsRAN_4G B=$1/b o=${TMPDIR:-/tmp}/nr_gnb_host; mkdir -p "$o"; printf '#ifndef DRAM_ATTR\n#define DRAM_ATTR\n#endif\n' > "$o/esp_attr.h"
printf '#include <stddef.h>\nvoid esp_fill_random(void *, size_t);\n' > "$o/esp_random.h"
inc="-include $repo/components/common/sdr_os/include/sdr_builtins.h -I$enb/host/stub -I$enb/host -I$phy -I$phy/include -I$nr -I$nr/include -I$here/.. -I$enb/m4
 -I$repo/components/common/esp_sdr/include -I$repo/components/common/sdr_os/include -I$o -I$repo/components/common/nr_l3/include -I$repo/components/modem/lte_ue"
own="$here/air.c $here/../nr_gnb_dl.c $here/../nr_gnb_ul.c $here/../nr_gnb_sib1.c"
obj="$o/air.o $o/nr_gnb_dl.o $o/nr_gnb_ul.o $o/nr_gnb_sib1.o"
src="$enb/m4/enb_prach.c $nr/host/ul_stubs.c $nr/nr_dl.c $nr/nr_front.c $repo/components/common/nr_l3/nr_rrc.c $nr/nr_code.c $nr/nr_ul.c $nr/nr_frame.c $phy/dl_rar.c"
for f in symbol_stream sequence crc zc_sequence pucch1a dft_pruned vecstub ul_precode cell_regs cbsegm tc_interl_lte rm_turbo ra turbo turbo_ref lte_tables system_info mac_pdu; do src="$src $phy/$f.c"; done
cf="-O2 -g -D_GNU_SOURCE -fno-strict-aliasing -fPIC -fvisibility=hidden -DPUSCH_ARENA_BYTES=36864"
# shellcheck disable=SC2086
{
cc $cf $inc -w -Desp_sdr_tx_loop_buf=no_banks -c "$enb/host/host_stubs.c" -o "$o/stubs.o"
for f in $own; do cc $cf $inc -Wall -Wextra -c "$f" -o "$o/$(basename "$f" .c).o"; done
cc $cf -w -I"$enb/proto_stream/host" $inc -shared -Wl,-Bsymbolic -Wl,--gc-sections -ffunction-sections -o "$o/libair.so" $obj $src "$o/stubs.o" -lm
cc $cf -w -I"$enb/proto_stream/host" $inc -I"$repo/components/common/nr_l3/include" -I"$repo/components/tower/core" -I"$repo/components/modem/lte_ue" -I"$repo/components/common/lte_sec/include" -Wl,--gc-sections -ffunction-sections -o "$o/loop_test" "$here/loop_test.c" "$here/../nr_gnb_sib1.c" "$repo/components/common/nr_l3/nr_rrc.c" "$nr/nr_ul.c" "$nr/nr_dl.c" "$nr/nr_code.c" "$phy/sequence.c" "$phy/crc.c" "$phy/vecstub.c" -lm
judge() {
	cc -march=native -DLV_HAVE_AVX2 -DLV_HAVE_AVX -DLV_HAVE_SSE -DLV_HAVE_FMA -D_GNU_SOURCE -DASSERTS_ENABLED -DENABLE_TIMEPROF -O2 -w -o "$o/$1" -I"$S/lib/include" -I"$B/lib/include" "$here/$1.c" \
	 -L"$o" -Wl,-rpath,"$o" -lair -Wl,--start-group $(find "$B/lib" -name 'libsrsran_phy.a' -o -name 'libsupport.a' -o -name 'libsrslog.a') -Wl,--end-group -lfftw3f -lm -lstdc++ -lpthread
}
}
judge judge_dl; judge judge_ul
bad=0
"$o/loop_test" 600 || bad=1; "$o/loop_test" 600 stranger || bad=1; "$o/loop_test" 100 load || bad=1
for prbs in 52 106 160; do for snr in 25 12; do "$o/judge_dl" $prbs $snr "${ROUNDS:-100}" "$o/sib1_$prbs.hex" || bad=1; done; done
for prbs in 52 106 160; do for snr in 15 0; do "$o/judge_ul" $prbs $snr "${ROUNDS:-100}" || bad=1; done; done
exit $bad
