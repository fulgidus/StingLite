#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""key_test's lines (stdin) against TS 33.501 annex A written out again with Python's own HMAC and SHA-256."""
import hashlib, hmac, sys
def kdf(key, fc, *p): return hmac.new(key, bytes([fc]) + b''.join(x + len(x).to_bytes(2, 'big') for x in p), hashlib.sha256).digest()
n = 0
for line in sys.stdin:
    sn, imsi, count, *h = line.split()
    ck, ik, rand, res, sqn, abba, *got = map(bytes.fromhex, h)
    sn, supi = sn.encode(), imsi.encode()
    star = kdf(ck + ik, 0x6b, sn, rand, res)[16:]
    ausf = kdf(ck + ik, 0x6a, sn, sqn); seaf = kdf(ausf, 0x6c, sn); amf = kdf(seaf, 0x6d, supi, abba)
    gnb = kdf(amf, 0x6e, int(count).to_bytes(4, 'big'), b'\1')
    want = [star, amf, gnb]
    want += [kdf(amf if t < 3 else gnb, 0x69, bytes([t]), b'\2')[16:] for t in range(1, 7)]
    if want != got: sys.exit('case %d differs: %s' % (n, [i for i in range(9) if want[i] != got[i]]))
    n += 1
print('  %d key chains (9 values each) equal to Python' % n)
sys.exit(n == 0)
