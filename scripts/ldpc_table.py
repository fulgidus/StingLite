#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""LDPC base graph 2 as C tables, from the text of TS 38.212 Table 5.3.2-3 (pdftotext -layout); optional check against
srsRAN's base_graph.c. usage: ldpc_table.py 38212.txt [base_graph.c] > nr_bg2.h"""
import re, sys
t = open(sys.argv[1]).read().split('\n')
a = [k for k, l in enumerate(t) if 'Table 5.3.2-3: LDPC base graph 2' in l][-1]
b = next(k for k in range(a + 5, len(t)) if re.match(r'^5\.3\.3', t[k]))
blocks, cur = [], ([], [])
for l in t[a + 1:b]:
    if 'ETSI' in l or 'H BG' in l or 'index' in l:
        if cur[0] or cur[1]: blocks.append(cur); cur = ([], [])
        continue
    if not re.fullmatch(r'[\s\d]*', l) or not l.strip(): continue
    n = [(m.start(), int(m[0])) for m in re.finditer(r'\d+', l)]
    # split at the widest gap when both halves are there
    v = [x for _, x in n]
    if len(n) >= 18:
        g = max(range(8, len(n) - 8), key=lambda i: n[i][0] - n[i - 1][0]); parts = [(0, v[:g]), (1, v[g:])]
    elif len(n) in (9, 10): parts = [(0 if n[0][0] < 75 else 1, v)]
    else: continue
    for s, p in parts:
        if len(p) in (9, 10): cur[s].append(p[-9:])
blocks.append(cur)
seq = [e for s in (0, 1) for x in blocks for e in x[s]]  # the left column runs over the page break first
rows = [[]]
for e in seq:
    # a row ends with its own parity column (10 + row; the first four rows: where the column falls)
    if rows[-1] and (rows[-1][-1][0] == 9 + len(rows) if len(rows) > 4 else e[0] <= rows[-1][-1][0]): rows.append([])
    rows[-1].append(e)
print(len(rows), 'rows', len(seq), 'edges', file=sys.stderr)
if len(sys.argv) > 2:
    s = open(sys.argv[2]).read(); s = s[s.index('BG2_matrices['):]; s = s[s.index('{'):s.index('};')]
    s = re.sub(r'//.*|/\*.*?\*/', '', s); m = [int(x) if x.isdigit() else -1 for x in re.findall(r'VOID_LIFT|NO_CNCT|\d+|[A-Z_]{3,}', s)]
    assert len(m) == 8 * 42 * 52, len(m)
    want = [[[c] + [m[(k * 42 + r) * 52 + c] for k in range(8)] for c in range(52) if m[r * 52 + c] not in (-1, 65535)] for r in range(42)]
    print('equal to srsRAN:', want == rows, [r for r in range(min(42, len(rows))) if want[r] != rows[r]][:9], file=sys.stderr)
    if want != rows: print([ (len(want[r]), len(rows[r])) for r in range(min(42,len(rows)))], file=sys.stderr)
print('/* SPDX-License-Identifier: AGPL-3.0-or-later */\n/* LDPC base graph 2, 38.212 table 5.3.2-3: made by scripts/ldpc_table.py from the standard\'s text. */')
print('static const uint8_t bg2_deg[42] = {%s};' % ','.join(str(len(r)) for r in rows))
print('static const uint8_t bg2_col[197] = {%s};' % ','.join(str(e[0]) for r in rows for e in r))
print('static const uint16_t bg2_shift[8][197] = {')
for k in range(8): print('{%s},' % ','.join(str(e[1 + k]) for r in rows for e in r))
print('};')
