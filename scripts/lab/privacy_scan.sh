#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# privacy_scan.sh <tree>: lab values that must never be published, searched in <tree> (e.g. a git archive export).
# Terms: private/privacy_terms.txt (one extended regex per line: frequencies, PCI, PLMN, operator, TAC, cell id,
# addresses), plus the crystal values of private/lab_cell/sdkconfig.cell and the MAC in private/board_mac (with :, -
# or nothing between bytes). Prints term numbers and file names only (all of them), never the values; exit 1 on any hit.
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd); T=${1:?usage: privacy_scan.sh <tree>}
P=$ROOT/private
terms=()
while IFS= read -r t; do [ -n "$t" ] && terms+=("$t"); done < <(grep -v '^#' "$P/privacy_terms.txt" 2>/dev/null)
while IFS= read -r v; do terms+=("(^|[^0-9])${v#-}([^0-9]|\$)"); done < <(grep -hE '^CONFIG_LTE_BOARD_XTAL_PPB=' "$P"/lab_cell/sdkconfig.cell{,20} 2>/dev/null | cut -d= -f2 | grep -v '^0$')
mac=$(grep -oiE '([0-9a-f]{2}[:-]?){5}[0-9a-f]{2}' "$P/board_mac" 2>/dev/null | head -1 | tr -d ':-')
[ -n "$mac" ] && terms+=("$(echo "$mac" | sed -E 's/(..)/\1[:-]?/g; s/\[:-\]\?$//')")
hits=0
for i in "${!terms[@]}"; do
	files=$(grep -rIilE --exclude-dir=.git --exclude-dir=private -e "${terms[$i]}" "$T")
	[ -n "$files" ] && { hits=1; echo "term $((i + 1)): $(echo "$files" | wc -l) file(s): $(echo $files)"; }
done
echo "privacy_scan: ${#terms[@]} terms, $([ $hits = 0 ] && echo clean || echo HITS)"
exit $hits
