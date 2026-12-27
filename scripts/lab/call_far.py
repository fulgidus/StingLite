#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""call_far.py: the far end of the 5G test call, on this computer.        python call_far.py [port of the cell]

    S3 phone <-radio-> S3 cell (lab build) <-USB-> this script

It is internet.py, which is also a phone itself: 10.45.2.1, UDP port 4750, with the messages and speech frames of
components/common/nr_l3/nr_call.c. It takes a call and says a made-up vowel, as the S3 phone does. When the call is over
it prints one line of counts and writes what a listener would have heard to .build/calls/<time>.wav (git-ignored). No
microphone, no loudspeaker; nothing of the call leaves this computer. A commercial phone cannot call it. How to:
docs/getting-started.md. Needs the system's speech coder library (Debian, Ubuntu: libopencore-amrnb0)."""
import array, ctypes, pathlib, struct, sys, time, wave
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import internet as net  # noqa: E402

FAR, PORT, HAND, BUNDLE = bytes([10, 45, 2, 1]), 4750, 0.14, 14              # s kept in hand, frames a packet: as the phone
DIAL, RING, ACCEPT, BYE, PROBE, ECHO = range(1, 7)
call = None


def vowel(samples):
    """The sound of components/common/amr/voice.c: pulses of 100 to 160 Hz and a little noise through a resonance."""
    noise = pulse = a = b = 0
    pcm = array.array('h')
    for at in range(samples):
        beat = at % 2667
        loud = beat if beat < 1333 else 2667 - beat
        noise, pulse = noise * 69069 + 1 & net.M, pulse + 1
        new = (noise >> 25) - 64
        if pulse >= 50 + loud // 44: pulse, new = 0, new + 3000
        a, b = new + int((a * 1690 - b * 922) / 1024), a
        pcm.append(int(a * loud / 1333))
    return pcm


def coded(pcm):
    """In frames of 20 ms, AMR at 4.75 kbit/s, without their first byte."""
    coder, frames = ctypes.c_void_p(amr.Encoder_Interface_init(0)), []
    for at in range(0, len(pcm) - 159, 160):
        frame = ctypes.create_string_buffer(32)
        amr.Encoder_Interface_Encode(coder, 0, (ctypes.c_short * 160)(*pcm[at:at + 160]), frame, 1)
        frames.append(frame.raw[1:13])
    return frames


class Call:
    def __init__(self, phone, port, number):
        self.phone, self.port, self.number, self.begin, self.last = phone, port, number, time.monotonic(), time.monotonic()
        self.came, self.rtt, self.sent, self.top = {}, [], 0, None

    def put(self, message):
        net.send(net.ip(net.UDP, FAR, self.phone, struct.pack('!HHHH', PORT, self.port, 8 + len(message), 0) + message))

    def tell(self, kind, at=0): self.put(struct.pack('!BBHI', 0xa1, 0x80 | kind, self.number, at & net.M))

    def speech(self, first, data):
        if self.top is None: self.top = first
        first = self.top + ((first - self.top + 0x8000 & 0xffff) - 0x8000)   # the 16 bits, the nearest
        for i in range(0, len(data) - 11, 12): self.came.setdefault(first + i // 12, (time.monotonic(), data[i:i + 12]))
        self.top = max(self.top, first)

    def report(self):
        """What a listener would have heard, HAND behind the first frame: a frame that is late or lost is concealed."""
        if not self.came: return print('call: over, no speech came', flush=True)
        first, end, pcm, missing = min(self.came), max(self.came) + 1, array.array('h'), 0
        start, decoder = self.came[first][0] + HAND, ctypes.c_void_p(amr.Decoder_Interface_init())
        lost = sum(n not in self.came for n in range(first, end))
        for n in range(first, end):
            here = n in self.came and self.came[n][0] <= start + (n - first) * 0.02
            sound = (ctypes.c_short * 160)()
            amr.Decoder_Interface_Decode(decoder, b'\x04' + (self.came[n][1] if here else bytes(12)), sound, int(not here))
            missing += not here
            pcm.extend(sound)
        folder = HERE.parents[1] / '.build/calls'
        folder.mkdir(parents=True, exist_ok=True)
        name = folder / time.strftime('%Y%m%d-%H%M%S.wav')
        with wave.open(str(name), 'wb') as w: w.setparams((1, 2, 8000, 0, 'NONE', '')), w.writeframes(pcm.tobytes())
        rtt = sorted(self.rtt) or [0]
        print(f'call: over after {self.last - self.begin:.1f} s; from the phone {end - first} frames: {lost} never came, {missing - lost} too late; '
              f'mean level {sum(map(abs, pcm)) // len(pcm)}; to the phone {self.sent} frames; there and back {rtt[len(rtt) // 2]} ms, at most {rtt[-1]}; {name}', flush=True)


def far(packet):
    """Under internet.py's lock: a packet of the phone. True: it was for us."""
    global call
    if len(packet) < 30 or packet[0] != 0x45 or packet[9] != net.UDP or packet[16:20] != FAR: return False
    p, port = packet[28:], packet[20] << 8 | packet[21]
    if p[0] >> 4 != 0xa: return True
    if not p[1] & 0x80:
        if call and p[1] == call.number & 0x7f and len(p) >= 16:
            call.last = time.monotonic()
            call.speech(p[2] << 8 | p[3], p[4:])
        return True
    if len(p) < 8: return True
    kind, number, at = p[1] & 0x7f, *struct.unpack('!HI', p[2:8])
    if kind == DIAL and not call:
        call = Call(packet[12:16], port, number)
        print('call: taken', flush=True)
        net.thread(talk, call)
    if not call or number != call.number: return True
    call.last = time.monotonic()
    if kind == DIAL: call.tell(ACCEPT)
    if kind == PROBE: call.tell(ECHO, at)
    if kind == ECHO: call.rtt.append(int(time.monotonic() * 1000) - at & net.M)
    if kind == BYE: call = None
    return True


def talk(me):
    """Thread: our side of the call, until the phone hangs up or has been silent for 8 s."""
    global call
    start = time.monotonic()
    while call is me and time.monotonic() - me.last < 8:
        with net.lock:
            me.put(struct.pack('!BBH', 0xa1, me.number & 0x7f, me.sent & 0xffff) + b''.join(SPEECH[(me.sent + i) % len(SPEECH)] for i in range(BUNDLE)))
            me.sent += BUNDLE
            if me.sent // BUNDLE % 12 == 0: me.tell(PROBE, int(time.monotonic() * 1000))
        time.sleep(max(0, start + me.sent * 0.02 - time.monotonic()))
    with net.lock:
        if call is me: call = None
        me.report()


if __name__ == '__main__':
    try: amr = ctypes.CDLL('libopencore-amrnb.so.0')                         # the system's library, not the phone's copy
    except OSError as reason: sys.exit(f'{reason}. Debian, Ubuntu: sudo apt install libopencore-amrnb0')
    for f in (amr.Encoder_Interface_init, amr.Decoder_Interface_init): f.restype = ctypes.c_void_p
    SPEECH, internet = coded(vowel(40000)), net.from_phone                   # 5 s, again and again
    net.from_phone = lambda packet: far(packet) or internet(packet)
    net.main(sys.argv[1:])
