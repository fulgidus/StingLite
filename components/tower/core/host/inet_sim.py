#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""inet_sim.py [LOSS]: scripts/lab/internet.py against a fake phone, on this computer alone. The phone is Linux's network
stack in a network namespace of its own; Cell below stands for the board, on a pty; LOSS percent of the packets are lost
each way (default 0); "circle": only the first check, which needs neither a phone nor sudo. Exit 0 when all pass. Needs sudo for `unshare -n` (the tests run as the normal user, nothing
outside is changed) and openssl. All parts end with this script, also when it is killed."""
import fcntl, hashlib, http.server, os, pathlib, pty, random, socket, ssl, struct, subprocess, sys, tempfile, threading, time, tty, types

HERE = pathlib.Path(__file__).resolve().parent
CELL = '10.45.0.1'


def blob(n): return (hashlib.sha256(b'%d' % n).digest() * (n // 32 + 1))[:n]


class Web(http.server.BaseHTTPRequestHandler):
    def reply(self, body):
        self.send_response(200)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self): self.reply(blob(int(self.path[1:])))
    def do_POST(self): self.reply(hashlib.sha256(self.rfile.read(int(self.headers['Content-Length']))).digest())
    def log_message(self, *args): pass


def serve(address, folder):
    """The test servers: http 18080, https 18443, UDP 18083 (answers twice what it gets)."""
    subprocess.run(['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes', '-keyout', folder + '/key', '-out',
                    folder + '/cert', '-days', '1', '-subj', '/CN=test'], check=True, stderr=subprocess.DEVNULL)
    plain, secure = (http.server.ThreadingHTTPServer((address, port), Web) for port in (18080, 18443))
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(folder + '/cert', folder + '/key')
    secure.socket = context.wrap_socket(secure.socket, server_side=True)
    echo = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    echo.bind((address, 18083))

    def answer():
        while True:
            data, who = echo.recvfrom(2048)
            echo.sendto(data * 2, who)
    for job in plain.serve_forever, secure.serve_forever, answer: threading.Thread(target=job, daemon=True).start()


def cell(loss):
    """The board between the pty and the phone's TUN device: asks for a packet every 5 ms."""
    tun, (port, name) = os.open('/dev/net/tun', os.O_RDWR), pty.openpty()
    fcntl.ioctl(tun, 0x400454ca, struct.pack('16sH22x', b'phone0', 0x1001))  # TUNSETIFF: IFF_TUN | IFF_NO_PI
    tty.setraw(name)
    print(os.ttyname(name), flush=True)

    def read(n):
        data = b''
        while len(data) < n: data += os.read(port, n - len(data))
        return data

    def down():
        time.sleep(2)                                    # internet.py has opened the port, which empties it
        while True:
            os.write(port, b'ip? 1020\r\nsr: some console text\r\n')
            packet = read(struct.unpack('!H', read(2))[0])
            if packet and random.random() * 100 >= loss: os.write(tun, packet)
            time.sleep(0.005)
    threading.Thread(target=down, daemon=True).start()
    while True:
        packet = os.read(tun, 2048)
        if packet[0] >> 4 != 4 or random.random() * 100 < loss: continue
        for at in range(0, len(packet), 24): os.write(port, (b'ip-' if at else b'ip+') + packet[at:at + 24].hex().encode() + b'\r\n')


def ask(name, kind):
    """A DNS question to the cell: the answer code and the addresses."""
    question = b''.join(bytes([len(part)]) + part.encode() for part in name.split('.')) + b'\0' + struct.pack('!HH', kind, 1)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(5)
        sock.sendto(struct.pack('!HHHHHH', 7, 0x100, 1, 0, 0, 0) + question, (CELL, 53))
        reply = sock.recv(2048)
    return reply[3] & 15, [socket.inet_ntoa(reply[-4 - 16 * i:][:4]) for i in range(reply[7])]


def web(address, port, path, body=None, name=None):
    """One request; the phone ends its side first, the answer is what comes until the server ends its own."""
    with socket.create_connection((address, port), timeout=300) as sock:
        if port != 18080:
            context = ssl.create_default_context()
            if not name: context.check_hostname, context.verify_mode = False, ssl.CERT_NONE
            sock = context.wrap_socket(sock, server_hostname=name)
        head = f'{"POST" if body else "GET"} {path} HTTP/1.0\r\nHost: {name}\r\nContent-Length: {len(body or b"")}\r\n\r\n'
        sock.sendall(head.encode() + (body or b''))
        if port == 18080: sock.shutdown(socket.SHUT_WR)
        reply = b''
        while data := sock.recv(65536): reply += data
        return reply.partition(b'\r\n\r\n')[2]


def udp(address):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(5)
        sock.sendto(blob(250), (address, 18083))
        return sock.recv(2048) == blob(250) * 2


def refused(address):
    try: socket.create_connection((address, 18099), timeout=10)
    except ConnectionRefusedError: return True


def circle(address):
    """Without a phone, the script's own functions: a phone with USB tethering on is a way out for this computer, too, and what
    goes out there comes back from the cell. A packet that the phone only forwards (63 hops left) is left alone, and a name
    that is asked again and again is looked up once a minute."""
    sys.path.insert(0, str(HERE.parents[3] / 'scripts/lab'))
    import internet
    phone, host, looked = bytes([10, 45, 0, 2]), socket.inet_aton(address), []
    internet.socket = types.SimpleNamespace(**vars(socket))
    internet.socket.getaddrinfo = lambda name, *_: looked.append(name) or [(0, 0, 0, '', ('192.0.2.1', 0))]
    syn = lambda port: internet.ip(6, phone, host, struct.pack('!HHIIBBHHH', port, 18080, 1, 0, 80, 2, 65535, 0, 0))
    forwarded = syn(5001)
    name = struct.pack('!HHHHHH', 7, 0x100, 1, 0, 0, 0) + b'\4test\0' + struct.pack('!HH', 1, 1)
    with internet.lock:
        internet.from_phone(syn(5000))
        internet.from_phone(forwarded[:8] + b'\x3f' + forwarded[9:])
    for port in range(6000, 6005):
        internet.dns(phone, port, name)
    return len(internet.tcps) == 1 and len(looked) < 3


def twenty(address):
    good = []
    jobs = [threading.Thread(target=lambda: good.append(web(address, 18080, '/50000') == blob(50000))) for _ in range(20)]
    for job in jobs: job.start()
    for job in jobs: job.join()
    return good == [True] * 20


def phone(address, loss):
    """In the namespace: all checks; the number that failed."""
    threading.Thread(target=cell, args=(float(loss),), daemon=True).start()
    threading.Thread(target=lambda: (sys.stdin.read(), os._exit(3)), daemon=True).start()   # the script is gone
    time.sleep(3)
    million, failed = blob(1000000), 0
    for name, check in (
            ('DNS: a public name', lambda: ask('example.com', 1)[1] != []),
            ('DNS: AAAA: no error, no answer', lambda: ask('example.com', 28) == (0, [])),
            ('DNS: no such name', lambda: ask('no-such-name.invalid', 1) == (3, [])),
            ('ping to the computer', lambda: subprocess.run(['ping', '-c3', address], stdout=subprocess.DEVNULL).returncode == 0),
            ('UDP: 250 bytes there, 500 back', lambda: udp(address)),
            ('https (OpenSSL, own certificate): 100 kB', lambda: web(address, 18443, '/100000') == blob(100000)),
            ('https to a public site, certificate checked', lambda: b'Example Domain' in web(ask('example.com', 1)[1][0], 443, '/', name='example.com')),
            ('1 MB down', lambda: web(address, 18080, '/1000000') == million),
            ('1 MB up', lambda: web(address, 18080, '/', million) == hashlib.sha256(million).digest()),
            ('20 connections at once, 50 kB each', lambda: twenty(address)),
            ('a port where nobody listens: refused', lambda: refused(address))):
        start = time.monotonic()
        try: good, note = check(), ''
        except OSError as error: good, note = False, repr(error)
        print(f'  {name:45} {"ok" if good else "FAIL"} {time.monotonic() - start:6.1f} s {note}', flush=True)
        failed += not good
    os._exit(failed)


if sys.argv[1:2] == ['phone']: phone(*sys.argv[2:])
if __name__ == '__main__':
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(('192.0.2.1', 9))                      # (sends nothing) this computer's address
        address = s.getsockname()[0]
    with tempfile.TemporaryDirectory() as folder: serve(address, folder)
    good = circle(address)
    print(f'  {"USB tethering: no circle":45} {"ok" if good else "FAIL"}', flush=True)
    if not good or sys.argv[1:] == ['circle']: sys.exit(not good)
    setup = ('ip link set lo up; ip tuntap add dev phone0 mode tun user $0; ip addr add 10.45.0.2/24 dev phone0; '
             'ip link set phone0 up mtu 1020; ip route add default dev phone0; exec setpriv --reuid $0 --regid $0 --init-groups "$@"')
    inner = subprocess.Popen(['sudo', '-n', 'unshare', '-n', 'sh', '-ec', setup, str(os.getuid()), sys.executable, __file__, 'phone',
                              address, *(sys.argv[1:] or ['0'])], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    relay = subprocess.Popen([sys.executable, HERE.parents[3] / 'scripts/lab/internet.py', inner.stdout.readline().strip()], stdout=subprocess.DEVNULL)
    for line in inner.stdout: print(line, end='', flush=True)
    failed = inner.wait()
    relay.kill()
    sys.exit(print(f'fake phone: {failed} failed' if failed else 'fake phone: PASS') or failed)
