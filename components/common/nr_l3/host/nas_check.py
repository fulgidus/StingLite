#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""nas_check.py <run.kamf> <run.keys> <nea 0|2> <first count up> <first count down> <out.txt>: NAS security of a logged run without our C code
(TS 33.501, Python's HMAC, AES and CMAC of `cryptography`). stdin: tshark's "direction<TAB>NAS hex". Every protected message: count, MAC, then
the plain text goes to out.txt (text2pcap's form) for tshark; the bearer keys must follow from the count K_gNB is made of."""
import hashlib, hmac, sys
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from cryptography.hazmat.primitives.cmac import CMAC
def kdf(key, fc, *p): return hmac.new(key, bytes([fc]) + b''.join(x + len(x).to_bytes(2, 'big') for x in p), hashlib.sha256).digest()
def key(k, kind, alg): return kdf(k, 0x69, bytes([kind]), bytes([alg]))[16:]
def ctr(k, count, dl, data): return Cipher(algorithms.AES(k), modes.CTR(count.to_bytes(4, 'big') + bytes([1 << 3 | dl << 2]) + bytes(11))).encryptor().update(data)
if sys.argv[1] == 'up':
    # up <run.keys> <nea> <out.hex>: "direction, planes, PDCP numbers, bearers, data" a block; TS 38.323 5.8: the SDAP octet in front is not ciphered
    k = bytes.fromhex(open(sys.argv[2]).read().replace('"', '').split(',')[2]); out = open(sys.argv[4], 'w'); n = 0
    for line in sys.stdin:
        d, planes, numbers, bearers, datas = line.rstrip('\n').split('\t')
        rest = iter(datas.split(','))
        for plane, sn, drb in zip(planes.split(','), numbers.split(','), bearers.split(',')):
            if plane != '2' or d != '0': continue
            data = bytes.fromhex(next(rest)); body = data[1:]
            if int(sys.argv[3]): body = Cipher(algorithms.AES(k), modes.CTR(int(sn).to_bytes(4, 'big') + bytes([int(drb) - 1 << 3]) + bytes(11))).encryptor().update(body)
            if data[0] != 0x81: sys.exit('  SDAP header %02x' % data[0])
            out.write('000000 ' + body.hex(' ') + '\n'); n += 1
    print('  %d uplink packets opened' % n); sys.exit(n == 0)
kamf = bytes.fromhex(open(sys.argv[1]).read())
bearer = open(sys.argv[2]).read().replace('"', '').split(',')[1:]
nea = int(sys.argv[3]); count = [int(sys.argv[4]), int(sys.argv[5])]
enc, mac = key(kamf, 1, nea), key(kamf, 2, 2)
out = open(sys.argv[6], 'w'); base = None; checked = plain = 0
for d, h in [(l.split()[0], h) for l in sys.stdin for h in l.split()[1].split(',')]:
    dl = int(d); nas = bytes.fromhex(h.replace(':', ''))
    if nas[1]:
        n = count[dl]
        if nas[6] != n & 255: sys.exit('  sequence number %d, not %d' % (nas[6], n))
        c = CMAC(algorithms.AES(mac)); c.update(n.to_bytes(4, 'big') + bytes([1 << 3 | dl << 2, 0, 0, 0]) + nas[6:])
        if c.finalize()[:4] != nas[2:6]: sys.exit('  MAC of ' + nas.hex())
        kind, nas = nas[1], nas[7:]
        if nea and kind in (2, 4): nas = ctr(enc, n, dl, nas)
        if nas[2] in (0x5e, 0x4c): base = n     # Security Mode Complete, Service Request
        if nas[2] == 0x4c and nea:              # its container is ciphered on its own
            at = 13; nas = nas[:at + 3] + ctr(enc, n, 0, nas[at + 3:])
        count[dl] += 1; checked += 1
    else: plain += 1
    out.write('000000 %02x %s\n' % (dl, nas.hex(' ')))
gnb = kdf(kamf, 0x6e, base.to_bytes(4, 'big'), b'\1')
if bearer != [key(gnb, 3, nea).hex(), key(gnb, 5, nea).hex(), key(gnb, 4, 2).hex(), key(gnb, 6, 2).hex()]: sys.exit('  bearer keys differ')
print('  %d protected NAS messages: count, MAC and ciphering right, %d plain ones; bearer keys right' % (checked, plain))
