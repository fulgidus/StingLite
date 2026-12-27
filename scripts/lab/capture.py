#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""capture.py <profile.txt> <log> <deadline_s>: one run of apps/lte_sockets with the console port kept open: load the
SIM (board.sim_load's exchange; nothing read before "SoftSIM profile loaded" is ever written anywhere), then every
console line to <log> with the seconds since the SIM was in, until the app's last line ("internal heap:") or the
deadline. Prints the app's own lines (lte_sockets / lte_netif) as they come. Exit 0 = the app ended by itself."""
import re, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import board as BOARD  # noqa: E402
from board import strip_ansi  # noqa: E402

deadline_s = float(sys.argv[3])
with BOARD.Port(timeout=0.2, write_timeout=3) as dev, open(sys.argv[2], 'w') as log:
    profile = BOARD.sim_load(sys.argv[1], dev)
    t0 = time.monotonic()
    log.write(f'# SIM loaded {time.strftime("%F %T")}\n')
    buf, done_at, low = b'', None, profile.lower()
    while time.monotonic() - t0 < deadline_s and (done_at is None or time.monotonic() < done_at):
        buf += dev.read(4096)
        *lines, buf = buf.split(b'\n')
        for raw in lines:
            line = strip_ansi(raw).rstrip(b'\r')
            if low in line.lower() or low[:32] in line.lower(): line = b'<redacted>'
            text = line.decode('utf8', 'replace')
            log.write(f'{time.monotonic() - t0:8.3f} {text}\n')
            if re.search(r'\b(lte_sockets|lte_netif): ', text): print(f'{time.monotonic() - t0:8.3f} {text}', flush=True)
            if 'internal heap:' in text and done_at is None: done_at = time.monotonic() + 2
    print(f'run ended after {time.monotonic() - t0:.1f} s: {"app done" if done_at else "DEADLINE"}', flush=True)
    sys.exit(0 if done_at else 2)
