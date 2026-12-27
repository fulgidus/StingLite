#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""internet.py: internet for the phones on the S3 cell, through this computer.        python internet.py [port]

    phone <-radio-> S3 cell <-USB-> this script <-normal sockets-> internet, local network

The cell (a lab build) hands every IPv4 packet of a phone that is not for the cell itself to this script. A TCP
connection ends here (class Tcp) and its bytes go on through a normal socket; so do UDP packets. DNS questions are
answered by this computer's own resolver, pings by its own `ping`. So a phone reaches what this computer reaches, and
nobody reaches the phone. No administrator rights, no network settings. Ctrl+C ends it; half a minute later the cell
is as it was. Needs Python 3.8 and pyserial. Tested on Linux only, meant for macOS and Windows too.

On the USB port (components/tower/core/tower_host.h) a phone's packet is hex in console lines, "ip+..." and "ip-...".
"ip? 1020": the radio can take a packet for a phone, of at most 1020 bytes. The answer is one, or after 0.3 s none.
Packets are only made when the radio asks, so nothing queues up here: a slow radio slows the sockets down, and they the
servers. Radio and USB repeat by themselves what is lost, so a very simple TCP is enough: what is not the next byte is
dropped, and what is not acknowledged within 3 s is all sent again.

Threads: one reads the port and handles the phones' packets, one writes to it, one per connection reads its socket,
one keeps the time. They share everything under one lock."""
import functools, itertools, os, queue, select, signal, socket, struct, subprocess, sys, threading, time
import serial, serial.tools.list_ports

CELL = bytes([10, 45, 0, 1])            # the cell's own address, which is the phones' DNS server
ICMP, TCP, UDP = 1, 6, 17
FIN, SYN, RST, PSH, ACK, M = 1, 2, 4, 8, 16, 0xffffffff
lock = threading.RLock()
tcps, udps = {}, {}                     # (protocol, phone, phone port, host, host port) -> Tcp; -> socket
answers = []                            # packets for the phones outside of TCP connections
out = queue.SimpleQueue()               # what the board gets next
asked, mtu = None, 0                    # when the board asked for a packet, None: it has its answer; the largest one


def thread(function, *arguments): threading.Thread(target=function, args=arguments, daemon=True).start()


def checksum(data):
    total = sum(struct.unpack(f'!{(len(data) + 1) // 2}H', data + b'\0' * (len(data) % 2)))
    total = (total & 0xffff) + (total >> 16)
    return ~(total + (total >> 16)) & 0xffff


def ip(proto, src, dst, body):
    """The IPv4 packet with this body, its checksums filled in."""
    at = {ICMP: 2, TCP: 16, UDP: 6}[proto]                                   # where the body has its checksum
    pseudo = b'' if proto == ICMP else src + dst + struct.pack('!HH', proto, len(body))
    body = body[:at] + struct.pack('!H', checksum(pseudo + body) or 0xffff) + body[at + 2:]
    head = struct.pack('!BBHIBBH4s4s', 0x45, 0, 20 + len(body), 0x4000, 64, proto, 0, src, dst)
    return head[:10] + struct.pack('!H', checksum(head)) + head[12:] + body


def send(*packets):
    """Under the lock: these answers wait for the board (a longer one than mtu is dropped). If it has asked, it
    gets a packet now: an answer, or a connection's, those with little to send first; after 0.3 s: none."""
    global asked
    answers.extend(p for p in packets if len(p) <= mtu)
    if asked is None: return
    packet = answers.pop(0) if answers else b''
    for flow in sorted(tcps.values(), key=lambda flow: len(flow.out) > mtu - 40):
        if packet: break
        packet = flow.packet()
        if packet: tcps[flow.key] = tcps.pop(flow.key)                       # the others' turn next
    if packet or time.monotonic() - asked > 0.3:
        asked = None
        out.put(struct.pack('!H', len(packet)) + packet)


def segment(key, seq, ack, flags, data=b'', options=b''):
    _, phone, port, host, to = key
    head = struct.pack('!HHIIBBHHH', to, port, seq & M, ack & M, 80 + 4 * len(options), flags, 65535, 0, 0)
    return ip(TCP, host, phone, head + options + data)


class Tcp:
    """A phone's connection; it begins with the phone's SYN. To the phone go our SYN, the bytes of self.out and, when
    the host has ended (self.eof), our FIN. self.una is the sequence number of the first of these that the phone has
    not acknowledged; self.sent of them are under way. self.ack is the next one that we want from the phone."""

    def __init__(self, key, seq):
        self.key, self.ack, self.una, self.sent, self.window, self.out = key, seq + 1 & M, 0, 0, 0, bytearray()
        self.syn, self.eof, self.done, self.fin, self.ack_due = True, False, False, False, False
        self.sock, self.sent_at, self.tries = None, 0.0, 0                   # syn: ours is not acknowledged yet
        thread(self.run)                                                     # done: our FIN is; fin: the phone's came

    def run(self):
        """Thread: connects, then reads the socket, never far ahead of the phone."""
        try:
            sock = socket.create_connection((socket.inet_ntoa(self.key[3]), self.key[4]), 20)
            sock.setblocking(False)                                          # nothing waits while it holds the lock
            with lock:
                if tcps.get(self.key) is not self: return                    # the phone has given up
                self.sock = sock
                send()
            while not self.eof:
                select.select([sock], [], [])
                with lock:
                    data = sock.recv(4096)
                    self.out += data
                    self.eof = not data
                    send()
                while len(self.out) > 8192: time.sleep(0.05)
        except OSError:                                                      # refused, no way there, broken
            with lock: self.close(RST | ACK)

    def packet(self):
        """The next packet for the phone; empty: there is nothing to send."""
        if not self.sock or self.syn and self.sent: return b''
        at, options = self.sent, struct.pack('!BBH', 2, 4, mtu - 40) if self.syn else b''   # our largest segment
        data = bytes(self.out[at:min(at + mtu - 40, self.window)])           # (nothing yet with our SYN: window 0)
        fin = self.eof and not self.syn and not self.done and at + len(data) == len(self.out)
        if not (self.syn or data or fin or self.ack_due): return b''
        if not at: self.sent_at = time.monotonic()
        self.sent, self.ack_due = at + self.syn + len(data) + fin, False
        return segment(self.key, self.una + at, self.ack, ACK | SYN * self.syn | FIN * fin | PSH * bool(data), data, options)

    def heard(self, seq, ack, flags, window, data):
        """A segment from the phone."""
        if flags & RST: return self.close()
        if flags & SYN or not self.sock: return                              # again: our answer is on its way
        new = ack - self.una & M                                             # so much is acknowledged
        if 0 < new <= self.syn + len(self.out) + (self.eof and not self.done):
            self.una, self.sent, new, self.syn = ack, max(self.sent - new, 0), new - self.syn, False
            self.done = self.done or new > len(self.out)
            del self.out[:new]
            self.sent_at, self.tries = time.monotonic(), 0
        self.window = window
        self.ack_due |= bool(data or flags & FIN or seq != self.ack)
        if seq == self.ack:
            try:
                taken = self.sock.send(data) if data else 0
                self.ack = self.ack + taken & M
                if flags & FIN and taken == len(data):
                    self.ack, self.fin = self.ack + 1 & M, True
                    self.sock.shutdown(socket.SHUT_WR)
            except BlockingIOError: pass                                     # a full socket: the phone sends it again
            except OSError: return self.close(RST | ACK)
        if self.fin and self.done: self.close(ACK)

    def close(self, flags=0):
        """The end; with flags: and a last segment for the phone."""
        if tcps.pop(self.key, None) is None: return
        self.out.clear()
        try: self.sock.shutdown(socket.SHUT_RDWR)                            # wakes its thread, which was the last user
        except (AttributeError, OSError): pass
        if flags: send(segment(self.key, self.una + self.sent, self.ack, flags))


def udp(key, sock):
    """Thread: what the host answers, until it has been silent for a minute."""
    _, phone, port, host, to = key
    try:
        while True:
            data = sock.recv(65535)
            with lock: send(ip(UDP, host, phone, struct.pack('!HHHH', to, port, 8 + len(data), 0) + data))
    except OSError:
        with lock: udps.pop(key).close()


@functools.lru_cache(1000)
def lookup(name, minute):
    """The IPv4 addresses and the answer code of a name, by this computer's resolver, once a minute: with USB tethering on it
    asks the phone, too, and the phone asks us; answered at once, that ends."""
    try: return sorted({a[4][0] for a in socket.getaddrinfo(name, 0, socket.AF_INET)})[:8], 0
    except (OSError, UnicodeError): return [], 3                             # no such name


def dns(phone, port, question):
    """Thread: a question for this computer's resolver. IPv4 addresses for type A, no answer for the other types."""
    end, name, addresses, code = 12, [], [], 0
    while question[end]:
        name.append(question[end + 1:end + 1 + question[end]].decode('latin1'))
        end += 1 + question[end]
    if question[end + 1:end + 5] == b'\0\1\0\1':                             # type A, class IN
        addresses, code = lookup('.'.join(name), time.time() // 60)
    reply = question[:2] + struct.pack('!HHHHH', 0x8180 | code, 1, len(addresses), 0, 0) + question[12:end + 5]
    reply += b''.join(struct.pack('!HHHIH', 0xc00c, 1, 1, 60, 4) + socket.inet_aton(a) for a in addresses)
    with lock: send(ip(UDP, CELL, phone, struct.pack('!HHHH', 53, port, 8 + len(reply), 0) + reply))


def ping(phone, host, echo):
    """Thread: answers a phone's ping when this computer's own ping has an answer."""
    command = ['ping', '-n' if os.name == 'nt' else '-c', '1', socket.inet_ntoa(host)]
    if subprocess.run(command, stdout=subprocess.DEVNULL).returncode == 0:
        with lock: send(ip(ICMP, host, phone, b'\0\0\0\0' + echo[4:]))


def from_phone(packet):
    """Under the lock: one packet. (The cell has checked that the source address is the phone's own.)"""
    proto, phone, host, body = packet[9], packet[12:16], packet[16:20], packet[20:]
    if packet[0] != 0x45 or packet[6] & 0x3f or packet[7] or host[0] in (0, 127) or host[0] >= 224 or packet[8] & 63:
        return    # a fragment, this computer's 127.x, multicast; not the phone's own (64 hops left) but forwarded by it:
                  # with USB tethering on, this computer's own traffic, which would come back here in a circle
    port, to = struct.unpack('!HH', body[:4])
    key = proto, phone, port, host, to
    if proto == ICMP and body[0] == 8: thread(ping, phone, host, body)
    elif proto == UDP and (host, to) == (CELL, 53): thread(dns, phone, port, body[8:])
    elif proto == UDP:
        if key not in udps:
            udps[key] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            udps[key].settimeout(60)
            udps[key].connect((socket.inet_ntoa(host), to))                  # connected: only this host is heard
            thread(udp, key, udps[key])
        udps[key].send(body[8:])
    elif proto == TCP:
        seq, ack, offset, flags, window = struct.unpack('!IIBBH', body[4:16])
        data = body[offset >> 4 << 2:]
        if key in tcps: tcps[key].heard(seq, ack, flags, window, data)
        elif flags & SYN: tcps[key] = Tcp(key, seq)
        elif not flags & RST: send(segment(key, ack, seq + len(data) + (flags & FIN), RST | ACK))   # an old connection


def clock():
    """Thread: what goes by the time."""
    for n in itertools.count():
        time.sleep(0.1)
        with lock:
            send()
            for flow in list(tcps.values()):
                if flow.sent and time.monotonic() - flow.sent_at > 3:        # not acknowledged: all of it again,
                    flow.sent, flow.tries = 0, flow.tries + 1                # 20 times, then the phone is gone
                    if flow.tries > 20: flow.close(RST | ACK)
        if n % 50 == 0: print(f'internet: {len(tcps)} TCP connections, {len(udps)} UDP', flush=True)


def write():
    """Thread: a write ends when the board has read it all. With a phone in trouble that takes seconds: no lock here."""
    while True: board.write(out.get())


def listen():
    """Reads the port for ever. The console's other lines are printed."""
    global asked, mtu
    text = packet = b''
    while True:
        *lines, text = (text + board.read(max(board.in_waiting, 1))).split(b'\n')
        for line in lines:
            kind = line[:3]
            if kind == b'ip?':
                asked, mtu = time.monotonic(), int(line[3:] or 0)
                with lock: send()
            elif kind in (b'ip+', b'ip-'):
                try:
                    packet = (packet if kind == b'ip-' else b'') + bytes.fromhex(line[3:].decode())
                    with lock:
                        if len(packet) == packet[2] << 8 | packet[3]: from_phone(packet)
                except (OSError, ValueError, IndexError, struct.error): pass   # no packet we understand, or no way there
            else: print(line.decode('ascii', 'replace').strip(), flush=True)


def main(names):
    """names: the port of the cell, or none: then the only board there is."""
    global board
    names = names or [p.device for p in serial.tools.list_ports.comports() if (p.vid, p.pid) == (0x303a, 0x1001)]
    if len(names) != 1: sys.exit(f'{len(names)} boards {names}: give the port of the cell: internet.py PORT')
    # The port's DTR and RTS lines are the chip's reset and boot lines, and "RTS without DTR" resets it. The system raises
    # both together when the port opens, which is harmless; pyserial would then set them one after the other. It must
    # not, and closing the port must leave them alone too (hupcl).
    serial.Serial._update_dtr_state = serial.Serial._update_rts_state = lambda self: None
    board = serial.Serial(names[0], timeout=1, exclusive=True)
    if os.name != 'nt': os.system(f'stty -hupcl < {names[0]}')
    signal.signal(signal.SIGINT, signal.default_int_handler)                 # a shell's background job ignores Ctrl+C
    thread(clock)
    thread(write)
    try: listen()
    except (OSError, KeyboardInterrupt) as reason: print('internet off', reason)


if __name__ == '__main__': main(sys.argv[1:])
