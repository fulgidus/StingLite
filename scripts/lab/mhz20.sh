#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# mhz20.sh build | flash | collect | run | verdict: the 20 MHz test image, apps/mhz20 (build dir .build/mhz20, or
# MHZ20_BUILD_DIR).
#   build   build.sh with MHZ20_LAB=1 (the image may transmit).
#   flash   flash.sh on this build dir. Hold the board lock (flock /tmp/lte_board.lock); flash the 10 MHz
#           image back afterwards.
#   collect [attempts=24] [dir]   attach attempts on the 20 MHz cell (cabled lab link only) in blocks: SIM profile loaded
#           if the board has none, logs in dir (default .build/runs/mhz20/collect_<time>), the summed funnel and the
#           heap printed. Takes the board lock itself (not with BOARD_LOCK_HELD=1). The image must be flashed before.
#           WINDOW: the attempt window in ms (10000). DL_MHZ: the cell's downlink (default: the board looks for it).
#   run     under the board lock: flash, collect N (8) attempts, flash the image RESTORE (default .build/lte_test_goal1, as fly.sh) back.
#   verdict <dir>...   the 20 MHz goal (>= 90 % of >= 100 bearers get a DNS reply) over collect dirs.
set -u
LAB=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); ROOT=$(cd "$LAB/../.." && pwd)
B=${MHZ20_BUILD_DIR:-$ROOT/.build/mhz20}
die() { echo "mhz20.sh: STOP: $*"; exit 1; }
# Only an image that may transmit flies: built by `build` (MHZ20_LAB=1).
lab_image() { grep -qx 'CONFIG_MHZ20_ALLOW_TX=y' "$B/sdkconfig" 2>/dev/null ||
	die "$B is not a lab build (no CONFIG_MHZ20_ALLOW_TX=y in its sdkconfig)"; }
case "${1:-}" in
build)
	MHZ20_LAB=1 bash "$LAB/build.sh" "$ROOT" mhz20 "$B" > /dev/null || die "build failed (see $B.ninja.log)"
	echo "built $B/mhz20.bin ($(stat -c %s "$B/mhz20.bin") B), $(grep -o 'LTE_BUILD_STAMP "[^"]*"' "$B/build_stamp/build_stamp.h")"
	;;
flash) lab_image; exec bash "$LAB/flash.sh" "$B" ;;
collect)
	n=${2:-24}; out=${3:-$ROOT/.build/runs/mhz20/collect_$(date +%H%M%S)}
	shell() { "$ROOT/.venv/bin/python" -I "$LAB/board.py" cmd "$@" 2>&1; }
	mkdir -p "$out" || die "no directory $out"
	# BOARD_LOCK_HELD=1: the caller holds the board lock from its flash on (no other image can come in between).
	[ -n "${BOARD_LOCK_HELD:-}" ] || { exec 9> /tmp/lte_board.lock; flock -w 600 9 || die "board busy"; }
	w=${WINDOW:-10000}; per=$((22000 / (w + 1500))); ((per < 1)) && per=1 # board.py cmd waits 30 s per command
	for ((done = 0; done < n; done += per)); do
		if shell "softsim status" | grep -q "SoftSIM profile empty"; then
			(cd "$ROOT" && .venv/bin/python -I "$LAB/board.py" sim private/sim/profile.txt > /dev/null 2>&1) || die "SIM load failed"
		fi
		shell "a20 attach $((n - done < per ? n - done : per)) 4 $w ${DL_MHZ:-} i-am-cabled" >> "$out/attach.log"
	done
	shell heap | grep -a "int_free" | tee "$out/heap.txt"
	grep -a "a20: attempt" "$out/attach.log" | grep -ao "stage=[a-z_0-9]*" | sort | uniq -c
	grep -a "a20: funnel" "$out/attach.log" | awk '{for (i = 3; i <= NF; i++) {split($i, kv, "="); if (!(kv[1] in sum)) order[++k] = kv[1]; sum[kv[1]] += kv[2]}}
		END {printf "mhz20 funnel:"; for (i = 1; i <= k; i++) printf " %s=%d", order[i], sum[order[i]]; print ""}' | tee "$out/funnel.txt"
	;;
run)
	lab_image; cd "$ROOT" || exit 1
	exec 9> /tmp/lte_board.lock; flock 9
	bash "$LAB/flash.sh" "$B" > /tmp/m20_flash.log 2>&1; echo "flash rc $?"
	BOARD_LOCK_HELD=1 bash "$LAB/mhz20.sh" collect "${N:-8}" "$B"_collect_$(date +%H%M%S) 2>&1 | tail -15
	bash "$LAB/flash.sh" "${RESTORE:-.build/lte_test_goal1}" > /tmp/m20_restore.log 2>&1; sleep 5
	echo "restored: $(.venv/bin/python -I "$LAB/board.py" cmd version | grep -o '^[0-9a-f]\{12\}')"
	;;
verdict)
	# The 20 MHz goal over collect dirs (one build): replies / bearers >= 90 % on >= 100 bearers. Bearers: attempts that
	# reached the bearer stage (Attach Accept in, RRC reconfiguration answered); replies: dns_reply. A reset or panic
	# line, or an attempt row short of the funnel's count, fails it.
	shift; [ $# -gt 0 ] || die "verdict needs collect dirs"
	for d in "$@"; do
		f=$(grep -ah "a20: funnel" "$d/attach.log" | awk '{for (i = 3; i <= NF; i++) {split($i, kv, "="); s[kv[1]] += kv[2]}}
			END {printf "%d %d %d", s["attempts"], s["bearer"], s["dns_reply"]}')
		rows=$(grep -ac "a20: attempt [0-9]* ret=" "$d/attach.log")
		bad=$(grep -acE "rst:0x|Guru Meditation|abort\(\)|Backtrace:" "$d/attach.log")
		echo "$d: attempts bearers replies = $f, rows=$rows, resets=$bad"
		echo "$f $rows $bad"
	done | awk '/^[0-9]/ {at += $1; be += $2; re += $3; if ($4 != $1) short++; bad += $5; next} {print}
		END {p = be ? 100 * re / be : 0; v = (bad || short) ? "FAIL" : be < 100 ? "INCOMPLETE" : p >= 90 ? "PASS" : "FAIL"
		     printf "mhz20 verdict: attempts=%d bearers=%d replies=%d (%.1f %%) resets=%d short=%d -> %s\n", at, be, re, p, bad, short, v}'
	;;
*) echo "usage: mhz20.sh build | flash | collect [attempts] [dir] | run | verdict <dir>..."; exit 2 ;;
esac
