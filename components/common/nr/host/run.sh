#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh <recordings> <decoded SIB1s>: nr_dl.c on recorded SIB1 slots (x86), then nr_sib1_parse()'s fields against tshark's.
set -eu
here=$(cd "$(dirname "$0")" && pwd); repo=$(cd "$here/../../../.." && pwd); enb=$repo/components/tower/enb; phy=$repo/components/common/lte_phy; l3=$repo/components/common/nr_l3
o=${TMPDIR:-/tmp}/nr_host; mkdir -p "$o"; printf '#ifndef DRAM_ATTR\n#define DRAM_ATTR\n#endif\n' > "$o/esp_attr.h"
inc="-include $repo/components/common/sdr_os/include/sdr_builtins.h -I$enb/host/stub -I$enb/host -I$phy -I$phy/include -I$here/../include
 -I$repo/components/common/esp_sdr/include -I$repo/components/common/sdr_os/include -I$o -I$l3/include -I$repo/components/modem/lte_ue"
src="$here/../nr_front.c $here/../nr_dl.c $here/../nr_code.c $enb/host/host_stubs.c"
for f in dft_pruned vecstub sequence crc; do src="$src $phy/$f.c"; done
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -fno-strict-aliasing -DPUSCH_ARENA_BYTES=36864 -ffunction-sections -Wl,--gc-sections $inc "$here/sib1_test.c" $src -lm -o "$o/sib1_test"
r=$1
# cells.txt: one cell a line: recording, PCI, CORESET 0's lowest tone from the LO, LO (kHz), first pilot symbol
while read -r log pci tone lo pilot; do "$o/sib1_test" "$r/$log" "$pci" "$tone" "$lo" "$pilot" < /dev/null || true; done < "$r/cells.txt"
# shellcheck disable=SC2086
cc -O2 -Wall -Wextra $inc "$here/sib1_fields.c" "$l3/nr_rrc.c" -o "$o/sib1_fields"
while read -r log pci rest; do python3 "$here/sib1_fields.py" "$o/sib1_fields" "$2/sib1_$pci.hex" "$2/sib1_$pci.txt"; done < "$r/cells.txt"
# The uplink as DAC words, C in place of the vector kernels.
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -Desp_sdr_tx_loop_buf=no_banks $inc -c "$enb/host/host_stubs.c" -o "$o/host_stubs.o"
src="$here/ul_wave_test.c $here/ul_stubs.c $here/../nr_ul.c $here/../nr_frame.c $here/../nr_front.c $here/../nr_dl.c $here/../nr_code.c $l3/nr_rrc.c"
for f in sequence crc dft_pruned vecstub; do src="$src $phy/$f.c"; done
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -fno-strict-aliasing -ffunction-sections -Wl,--gc-sections -I"$enb/proto_stream/host" $inc $src "$o/host_stubs.o" -lm -o "$o/ul_wave_test"
while read -r log pci tone lo pilot; do "$o/ul_wave_test" "$2/sib1_$pci.hex" "$pci" "$pilot"; done < "$r/cells.txt"
