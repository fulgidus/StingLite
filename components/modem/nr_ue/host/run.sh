#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh [SNR ...]: the phone's first access against the cell's code on the PC (link_test.c).
set -eu
here=$(cd "$(dirname "$0")" && pwd); c=$(cd "$here/../../.." && pwd); phy=$c/common/lte_phy; nr=$c/common/nr; enb=$c/tower/enb; gnb=$c/tower/nr
o=${TMPDIR:-/tmp}/nr_link; mkdir -p "$o"; printf '#ifndef DRAM_ATTR\n#define DRAM_ATTR\n#endif\n' > "$o/esp_attr.h"
inc="-include $c/common/sdr_os/include/sdr_builtins.h -I$enb/host/stub -I$enb/host -I$phy -I$phy/include -I$nr -I$nr/include -I$gnb -I$enb/m4 -I$c/common/nr_l3/include -I$here/../include -I$here/../../phy10
 -I$c/common/esp_sdr/include -I$c/common/sdr_os/include -I$o -I$c/modem/lte_ue"
src="$here/link_test.c $here/../nr_camp.c $here/../../phy10/prach_gen.c $o/air.o $gnb/nr_gnb_dl.c $gnb/nr_gnb_ul.c $gnb/nr_gnb_sib1.c $enb/m4/enb_prach.c $nr/host/ul_stubs.c"
for f in nr_dl nr_front nr_frame nr_code nr_ul; do src="$src $nr/$f.c"; done
for f in sequence crc zc_sequence dft_pruned vecstub; do src="$src $phy/$f.c"; done
rm -f "$o/link_test"
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -fno-strict-aliasing -ffunction-sections $inc -c "$gnb/host/air.c" -o "$o/air.o" && objcopy --globalize-symbol=gnb "$o/air.o"
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -fno-strict-aliasing -ffunction-sections -Wl,--gc-sections -Desp_sdr_tx_loop_buf=no_banks $inc -c "$enb/host/host_stubs.c" -o "$o/stubs.o"
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -fno-strict-aliasing -ffunction-sections -Wl,--gc-sections $inc $src "$c/common/nr_l3/nr_rrc.c" "$o/stubs.o" -lm -o "$o/link_test"
for s in ${*:-20 5}; do "$o/link_test" "$s" 20; done
# The same air under a whole sign-in: signin_test.c with the layers of nr_l3.
l3=$c/common/nr_l3; ue=$c/modem/lte_ue; core=$c/tower/core; uicc=$c/../third_party/onomondo-uicc; ss=$uicc/src/softsim
top="$l3/nr_ue.c $l3/nr_core.c $l3/nr_nas.c $l3/nr_rrc.c $l3/nr_link.c $l3/nr_sec.c $c/common/lte_sec/s3_lte_sec.c $core/tower_attach.c $core/tower_core.c $core/tower_dl.c
 $ue/s3_softsim.c $ue/s3_lte_dl.c $uicc/utils/ss_profile.c $ss/milenage/milenage.c $ss/milenage/milenage_usim.c $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c"
rm -f "$o/signin_test" "$o"/top/*; mkdir -p "$o/top"
also="-I$l3/include -I$c/common/lte_sec/include -I$ue -I$core -I$uicc/include -I$ss"
# shellcheck disable=SC2086
(cd "$o/top" && cc -O2 -g -w -D_GNU_SOURCE -DCONFIG_USE_SYSTEM_HEAP -fno-strict-aliasing -ffunction-sections $also -I$phy -I$nr/include -c $top)
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -fno-strict-aliasing -ffunction-sections -Wl,--gc-sections $inc $also $(echo "$src" | sed "s|link_test.c|signin_test.c|") "$o"/top/*.o "$o/stubs.o" -lm -o "$o/signin_test"
for s in ${*:-20 5}; do "$o/signin_test" "$s" 5; "$o/signin_test" "$s" 5 106; done
