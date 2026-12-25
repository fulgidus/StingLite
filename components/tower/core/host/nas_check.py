#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""NAS security of a logged attach, checked without our C code: HMAC from the Python library, AES and CMAC from
`cryptography` (OpenSSL). stdin: tshark's "direction<TAB>NAS hex" per message; arguments: the run's K_ASME file,
its AS key file, "eea0" or "eea2", then the expected plain messages in order, "dl:075d022" (a hex prefix each)."""
import hashlib
import hmac
import sys

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from cryptography.hazmat.primitives.cmac import CMAC


def kdf(key, fc, *parameters):
    s = bytes([fc]) + b"".join(p + len(p).to_bytes(2, "big") for p in parameters)
    return hmac.new(key, s, hashlib.sha256).digest()


kasme = bytes.fromhex(open(sys.argv[1]).read())
as_keys = open(sys.argv[2]).read().replace('"', "").split(",")[1:]
eea = int(sys.argv[3][3])
expected = sys.argv[4:]
k_enc, k_int = (kdf(kasme, 0x15, bytes([kind]), bytes([alg]))[16:] for kind, alg in ((1, eea), (2, 2)))
k_enb = kdf(kasme, 0x11, bytes(4))  # The Security Mode Complete's UL NAS COUNT: 0
if as_keys != [kdf(k_enb, 0x15, bytes([kind]), bytes([alg]))[16:].hex() for kind, alg in ((3, eea), (5, eea), (4, 2))]:
    sys.exit("  AS keys differ")

count = [0, 0]
seen = []
for line in sys.stdin:
    direction, nas = line.split()
    dl, nas = int(direction), bytes.fromhex(nas)
    if nas[5] != count[dl]:
        sys.exit(f"  {nas.hex()}: sequence number, not {count[dl]}")
    head = count[dl].to_bytes(4, "big") + bytes([dl << 2, 0, 0, 0])
    mac = CMAC(algorithms.AES(k_int))
    mac.update(head + nas[5:])
    if mac.finalize()[:4] != nas[1:5]:
        sys.exit(f"  {nas.hex()}: MAC")
    plain = nas[6:]
    if eea and nas[0] >> 4 in (2, 4):
        plain = Cipher(algorithms.AES(k_enc), modes.CTR(head + bytes(8))).encryptor().update(plain)
    seen.append(("dl:" if dl else "ul:") + plain.hex())
    count[dl] += 1
if len(seen) != len(expected) or not all(s.startswith(e) for s, e in zip(seen, expected)):
    sys.exit("  messages differ: " + " ".join(seen))
print(f"  {len(seen)} NAS messages: every MAC, COUNT and deciphered text right, AS keys right")
