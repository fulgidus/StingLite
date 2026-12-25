#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""kasme_check.py <file>: an independent calculation of the tower's authentication vector (Milenage f2..f5 of
TS 35.206 on OpenSSL's AES, K_ASME of TS 33.401 A.2 on hashlib). The file holds one line of hex fields from
core_test: K OPc RAND AUTN serving-network XRES K_ASME (published test keys only). Exit 0 when XRES and K_ASME agree."""
import hashlib, hmac, sys
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes

k, opc, rand, autn, sn, xres, kasme = (bytes.fromhex(f) for f in open(sys.argv[1]).read().split())
aes = lambda b: (lambda e: e.update(b) + e.finalize())(Cipher(algorithms.AES(k), modes.ECB()).encryptor())
xor = lambda a, b: bytes(x ^ y for x, y in zip(a, b))
temp = aes(xor(rand, opc))
def out(rot, c):   # OUTn = E_K(rot(TEMP xor OPc, r) xor c) xor OPc, r in bytes
    x = xor(temp, opc)
    x = x[rot:] + x[:rot]
    return xor(aes(xor(x, bytes(15) + bytes([c]))), opc)
res, ak, ck, ik = out(0, 1)[8:], out(0, 1)[:6], out(4, 2), out(8, 4)
s = b'\x10' + sn + b'\x00\x03' + autn[:6] + b'\x00\x06'   # FC, SN id, SQN xor AK
mine = hmac.new(ck + ik, s, hashlib.sha256).digest()
ok = res == xres and mine == kasme
print('  K_ASME for serving network %s: %s' % (sn.hex(), 'independent calculation agrees' if ok else 'MISMATCH'))
sys.exit(0 if ok else 1)
