# SPDX-License-Identifier: AGPL-3.0-or-later
"""board.py: the S3 board's console and flashing settings for the lab scripts, and the one way to open its port.

Console and flashing on the chip's USB-Serial-JTAG. `python -I board.py port` prints the port, `... sim <profile>`
loads the SoftSIM profile, `... cmd [-t seconds] <command>...` types console commands and prints the replies.

Port rule: opening the USB-Serial-JTAG with pyserial resets the chip (pyserial sets DTR, then RTS, one after the
other, and passes through "RTS without DTR" = reset). So the port is opened by Port only: raw fd, termios raw,
CLOCAL|CREAD, HUPCL cleared, and never an ioctl that sets or clears DTR or RTS (the kernel raises both together at
open: the neutral state). scripts/load_sim.py (pyserial) is the user's loader; the lab loads through sim_load here."""
import fcntl
import os
import re
import select
import sys
import termios
import time
from pathlib import Path

# The board: LAB_BOARD_MAC (aa:bb:cc:dd:ee:ff), else the one line of private/board_mac. Never any other port.
_MAC_FILE = Path(__file__).resolve().parents[2] / 'private' / 'board_mac'
S3_MAC = (os.environ.get('LAB_BOARD_MAC') or (_MAC_FILE.read_text().strip() if _MAC_FILE.exists() else '')).upper()
if not re.fullmatch(r'([0-9A-F]{2}:){5}[0-9A-F]{2}', S3_MAC):
    sys.exit('board.py: set LAB_BOARD_MAC or private/board_mac to the board\'s MAC (aa:bb:cc:dd:ee:ff)')
PORT = f'/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_{S3_MAC}-if00'

PROMPT = 'lte>'      # the console prompt ('lte> '; compared after trailing blanks are stripped)
INTERRUPT = b'\x03'   # Ctrl-C: cancels a half-typed command or an interrupted upload


class Port:
    """The board console (pyserial's read/write/reset_input_buffer subset) opened by the port rule above. read() waits
    up to timeout for data and returns b'' when none came; a port that reports data but gives none (USB gone: reset,
    unplugged) raises OSError. write() writes everything or raises TimeoutError after write_timeout. One user at a
    time (an exclusive advisory lock, as pyserial's exclusive=True)."""

    def __init__(self, path=None, timeout=0.12, write_timeout=2.0):
        self.path, self.timeout, self.write_timeout = path or PORT, timeout, write_timeout
        self.fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            a = termios.tcgetattr(self.fd)
            a[0] = 0                                                   # iflag: raw
            a[1] = 0                                                   # oflag
            a[2] = (a[2] & ~(termios.HUPCL | termios.CSIZE | termios.PARENB | termios.CSTOPB)) | \
                termios.CS8 | termios.CLOCAL | termios.CREAD           # cflag: HUPCL cleared
            a[3] = 0                                                   # lflag: no echo, no canon
            a[6][termios.VMIN] = 0
            a[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, a)             # speed kept: never B0
        except BaseException:
            os.close(self.fd)
            raise

    def read(self, n=4096):
        if not select.select([self.fd], [], [], self.timeout)[0]:
            return b''
        try:
            data = os.read(self.fd, n)
        except BlockingIOError:
            return b''
        if not data:
            raise OSError(f'{self.path}: readable but no data (the board reset or the USB went away)')
        return data

    def write(self, data):
        view, end = memoryview(bytes(data)), time.monotonic() + self.write_timeout
        while view:
            left = end - time.monotonic()
            if left <= 0 or not select.select([], [self.fd], [], left)[1]:
                raise TimeoutError(f'{self.path}: write timed out ({len(view)} bytes left)')
            try:
                view = view[os.write(self.fd, view):]
            except BlockingIOError:
                pass
        return len(data)

    def reset_input_buffer(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def strip_ansi(b):
    return re.sub(rb"\x1b\[[0-9;]*[a-zA-Z]", b"", b)


def wait_for(device, markers, *, lines=True, timeout=5):
    """Wait for one of markers (a whole line, or anywhere when lines=False); nothing read is shown."""
    pending = b""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        pending += device.read(256)
        if lines:
            *complete, pending = pending.split(b"\n")
            for line in complete:
                candidate = strip_ansi(line).strip()
                if candidate in markers:
                    return candidate
        else:
            for marker in markers:
                if marker in strip_ansi(pending):
                    return marker
        pending = pending[-512:]
    raise TimeoutError("The S3 did not acknowledge the SoftSIM transfer.")


def sim_load(path, device):
    """Load a SoftSIM hex profile over an open Port (no reset). Raises ValueError when it is not one or the board
    refuses. Returns the profile."""
    profile = Path(path).read_bytes()[:515].rstrip(b"\r\n")
    if len(profile) > 512 or len(profile) % 2 or not re.fullmatch(rb"[0-9a-fA-F]+", profile):
        raise ValueError("Expected a decrypted SoftSIM profile in hex format.")
    device.reset_input_buffer()
    device.write(INTERRUPT + b"\r")   # cancel an interrupted upload first
    wait_for(device, (PROMPT.encode(),), lines=False)
    device.reset_input_buffer()
    device.write(f"softsim load {len(profile)}\r".encode("ascii"))
    wait_for(device, (b"SoftSIM ready",))
    device.write(profile + b"\n")
    if wait_for(device, (b"SoftSIM profile loaded", b"SoftSIM profile rejected")) != b"SoftSIM profile loaded":
        raise ValueError("The S3 rejected the SoftSIM profile.")
    return profile


def cmd(commands, timeout=30.0):
    """Type each command, print its reply (until the prompt comes back, or timeout seconds)."""
    with Port(timeout=0.3) as s:
        s.reset_input_buffer()
        for command in commands:
            s.write((command + "\r").encode())
            buf, end = b"", time.monotonic() + timeout
            while time.monotonic() < end and not strip_ansi(buf).rstrip().endswith(PROMPT.encode()):
                buf += s.read(4096)
            print(f">>> {command}  ({time.strftime('%T')})")
            print(strip_ansi(buf).decode("utf8", "replace"))
            print("---", flush=True)


def main(argv):
    if argv == ['port']:
        print(PORT)
        return 0
    if argv == ['mac']:
        print(S3_MAC)
        return 0
    if argv[:1] == ['cmd'] and len(argv) > 1:
        timeout = 30.0
        if argv[1] == '-t':
            timeout, argv = float(argv[2]), argv[2:]
        cmd(argv[1:], timeout)
        return 0
    if len(argv) == 2 and argv[0] == 'sim':
        try:
            with Port(timeout=0.2, write_timeout=3) as device:
                sim_load(argv[1], device)
        except (OSError, ValueError) as error:
            print(error, file=sys.stderr)
            return 1
        print("SoftSIM profile loaded into S3 RAM.")
        return 0
    print('usage: board.py port | mac | sim <profile> | cmd [-t seconds] <command>...', file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
