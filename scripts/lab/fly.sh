#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# fly.sh <build dir> [runs=1] [per-run deadline s=420]: one hold on the board with an app build, then the goal-1
# image back. Under the board lock for the whole hold (never broken), at most HOLD s (840): flash, stamp check, per
# run: capture.py (SIM load + console to .build/runs/fly_<time>/run<N>.log; with CMD=<console command> instead
# scripts/load_sim.py, CMD typed 4 s after the SIM, FOLLOW s of console, default 150), `reset` between runs; then
# always (EXIT trap, still under the lock) the goal-1 image back (RESTORE, default .build/lte_test_goal1), stamp checked.
set -u
LAB=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); ROOT=$(cd "$LAB/../.." && pwd)
cd "$ROOT" || exit 1
B=$(realpath "$1"); N=${2:-1}; PER=${3:-420}; R=$(realpath "${RESTORE:-.build/lte_test_goal1}"); HOLD=${HOLD:-840}
# Only a lab build flies (not the example cell): build with LTE_SOCKETS_LAB=1. SCAN=1: a
# receive-only apps/cell_scan image instead (no cell, no SIM): its sdkconfig marker, and no transmit code in its ELF
# (nm, as the build's own no_tx.cmake check); each ';'-separated command of CMD typed by board.py, FOLLOW s each.
if [ -n "${SCAN:-}" ]; then
	NM=$(ls ~/.espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32s3-elf-nm 2>/dev/null | tail -1)
	{ grep -qx 'CONFIG_CELL_SCAN_RX_ONLY=y' "$B/sdkconfig" 2>/dev/null && [ -n "$NM" ] &&
		"$NM" "$B"/*.elf > /dev/null && ! "$NM" "$B"/*.elf | grep -qE ' [TtWw] (esp_sdr_dac_|esp_sdr_tx_)'; } ||
		{ echo "fly.sh: STOP: SCAN=1 but $B is not a receive-only cell_scan build"; exit 1; }
else
	# The lab cell's frequency: DL_MHZ, or in a 20 MHz build (LTE_CELL_20MHZ=1) the cells it may join
	key=LTE_CELL_DL_MHZ file=sdkconfig.cell
	grep -qx 'CONFIG_LTE_CELL_20MHZ=y' "$B/sdkconfig" 2>/dev/null && key=LTE_CELL_JOIN_KHZ file=sdkconfig.cell20
	{ grep -qx 'CONFIG_LTE_NETIF_ALLOW_TX=y' "$B/sdkconfig" 2>/dev/null &&
		grep -qxF "$(grep "^CONFIG_$key=" "private/lab_cell/$file" || echo none)" "$B/sdkconfig"; } ||
		{ echo "fly.sh: STOP: $B is not a lab build (its sdkconfig has no CONFIG_LTE_NETIF_ALLOW_TX=y with the lab cell's $key)"; exit 1; }
fi
D=$ROOT/.build/runs/fly_$(date +%Y%m%d-%H%M%S); mkdir -p "$D"
PY="python3 -I"; [ -x .venv/bin/python ] && PY=".venv/bin/python -I"
stamp() { $PY $LAB/board.py cmd version | grep -o '^[0-9a-f]\{12\}\S*'; }
want() { grep -o 'LTE_BUILD_STAMP "[^"]*"' "$1/build_stamp/build_stamp.h" | cut -d'"' -f2; }
exec 9> /tmp/lte_board.lock; echo "waiting for the board lock $(date +%T)"; flock 9
T0=$(date +%s); FLASHED=
restore() {
	if [ -n "$FLASHED" ]; then bash $LAB/flash.sh "$R" >> "$D/flash.log" 2>&1; sleep 5
		echo "restored: board $(stamp) want $(want "$R")" | tee -a "$D/summary.txt"; fi
	echo "hold $(( $(date +%s) - T0 )) s, end $(date +%T)" | tee -a "$D/summary.txt"
}
trap restore EXIT; trap 'exit 1' INT TERM HUP
echo "lock $(date +%T), folder $D" | tee -a "$D/summary.txt"
FLASHED=1; bash $LAB/flash.sh "$B" >> "$D/flash.log" 2>&1 || { echo "flash failed"; exit 1; }
sleep 5; v=$(stamp); echo "board $v want $(want "$B")" | tee -a "$D/summary.txt"
[ "$v" = "$(want "$B")" ] || exit 1
for i in $(seq 1 "$N"); do
	left=$(( HOLD - 75 - ($(date +%s) - T0) )); [ "$left" -lt 60 ] && { echo "no time left for run $i"; break; }
	[ "$left" -gt "$PER" ] && left=$PER
	echo "=== run $i $(date +%T) (deadline $left s)" | tee -a "$D/summary.txt"
	if [ -n "${SCAN:-}" ]; then
		IFS=';' read -ra cmds <<< "${CMD:-selftest}"
		timeout "$left" $PY $LAB/board.py cmd -t "${FOLLOW:-150}" "${cmds[@]}" > "$D/run$i.log" 2>&1
		echo "run $i: ${#cmds[@]} commands, $(grep -c '^---' "$D/run$i.log") answered" | tee -a "$D/summary.txt"
	elif [ -z "${CMD:-}" ]; then
		$PY $LAB/capture.py private/sim/profile.txt "$D/run$i.log" "$left" 2>&1 | tee -a "$D/summary.txt"
	else
		{ sleep 4; echo "$CMD"; } | timeout "${FOLLOW:-150}" python3 -I scripts/load_sim.py --port "$($PY $LAB/board.py port)" \
			private/sim/profile.txt > "$D/run$i.log" 2>&1
		echo "run $i: $(grep -c 'SoftSIM profile loaded' "$D/run$i.log") SIM loaded, boot lines $(grep -c 'rst:' "$D/run$i.log")" | tee -a "$D/summary.txt"
	fi
	if [ "$i" -lt "$N" ]; then $PY $LAB/board.py cmd -t 4 reset > /dev/null 2>&1; sleep 4; fi
done
