#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""sib1_fields.py <program> <SIB1 hex> <tshark -V text of the same>: every field against tshark's reading."""
import re, subprocess, sys
got = dict(l.split(' ', 1) if ' ' in l else (l, '') for l in subprocess.run([sys.argv[1], sys.argv[2]], capture_output=True, text=True).stdout.splitlines())
t = open(sys.argv[3]).read()
def one(pat, conv=str, n=0, default=None):
    m = re.findall(pat, t)
    return conv(m[n]) if len(m) > n else default
def riv(v): v = int(v); s, l = v % 275, v // 275 + 1; return '%d+%d' % ((s, l) if s + l <= 275 else (274 - s, 277 - l))
def sliv(v): s, l = v % 14, v // 14 + 1; return '%d+%d' % ((s, l) if s + l <= 14 else (13 - s, 16 - l))
def times(tag, k, default):
    m = re.search(tag + r'(.*?)(?=\n {0,60}(?:bcch-Config|msg3-DeltaPreamble|p0-Nominal|pucch-ConfigCommon))', t, re.S)
    out = []
    for item in re.split(r'TimeDomainResourceAllocation\n', m[1])[1:]:
        kk = re.search(k + r': (\d+)', item); out.append('%s:%s' % (kk[1] if kk else default, sliv(int(re.search(r'startSymbolAndLength: (\d+)', item)[1]))))
    return ' '.join(out)
d = re.findall(r'MCC-MNC-Digit: (\d)', t); num = lambda s: str(int(re.search(r'-?\d+', s)[0]))
want = {'rc': '0', 'mcc': ''.join(d[:3]), 'mnc': ''.join(d[3:5]), 'tac': one(r'trackingAreaCode: ([0-9a-f]+)'), 'point_a': one(r'offsetToPointA: (\d+)'),
 'carrier': one(r'offsetToCarrier: (\d+)'), 'carrier_prbs': one(r'carrierBandwidth: (\d+)'), 'down': one(r'locationAndBandwidth: (\d+)', riv),
 'up': one(r'locationAndBandwidth: (\d+)', riv, 1), 'up_arfcn': one(r'absoluteFrequencyPointA: (\d+)'), 'up_prbs': one(r'carrierBandwidth: (\d+)', str, 1),
 'prach_index': one(r'prach-ConfigurationIndex: (\d+)'), 'prach_start': one(r'msg1-FrequencyStart: (\d+)'), 'prach_zone': one(r'zeroCorrelationZoneConfig: (\d+)'),
 'prach_root': one(r'l839: (\d+)'), 'ra_window_slots': one(r'ra-ResponseWindow: sl(\d+)'), 'contention_sf': one(r'ra-ContentionResolutionTimer: sf(\d+)'),
 'pucch_set': one(r'pucch-ResourceCommon: (\d+)'), 'pucch_hopping_id': one(r'hoppingId: (\d+)'), 'pdsch': times('pdsch-TimeDomainAllocationList', 'k0', '0'),
 'pusch': times('pusch-TimeDomainAllocationList', 'k2', '1')}
bad = [k for k in want if got.get(k) != want[k]]
for k in bad: print('  %s: ours %s, tshark %s' % (k, got.get(k), want[k]))
print('%s: %d fields, %d differ; not compared: %s' % (sys.argv[2].split('/')[-1], len(want), len(bad), ' '.join('%s=%s' % (k, got[k]) for k in got if k not in want)))
print('   PDSCH', got.get('pdsch'), '| PUSCH', got.get('pusch'))
sys.exit(bool(bad))
