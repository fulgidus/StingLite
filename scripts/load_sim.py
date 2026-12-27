# SPDX-License-Identifier: AGPL-3.0-or-later
"""Load a SoftSIM profile into an ESP32-S3 running apps/lte_sockets, then show the board's output.

Usage: python3 scripts/load_sim.py --port /dev/ttyACM0 profile.txt

After loading, the board's console is shown until Ctrl-C, and lines you type are sent to the board (for its
lab console). The board forgets the SIM at every reset: run this again after each reset or flash.
Linux and macOS. The profile itself is never printed.

The port is opened without touching the DTR/RTS lines: on the S3's USB serial port, the usual way of opening
(pyserial, idf.py monitor) resets the chip, which would erase the SIM again.
"""

import argparse
import os
import re
import select
import sys
import termios
import time

PROFILE_HEX_MAX = 512
ANSI = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0  # raw: no input, output or line processing
    a[2] = (a[2] & ~(termios.HUPCL | termios.CSIZE | termios.PARENB | termios.CSTOPB)) | \
        termios.CS8 | termios.CLOCAL | termios.CREAD  # HUPCL off: closing does not reset either
    a[6][termios.VMIN] = a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def read(fd, timeout):
    if select.select([fd], [], [], timeout)[0]:
        try:
            return os.read(fd, 4096)
        except BlockingIOError:
            pass
    return b""


def wait_for(fd, markers, timeout=10.0):
    """Read until one of the markers shows up; return it. What is read here is not shown."""
    seen = b""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        seen = (seen + read(fd, 0.2))[-2048:]
        for marker in markers:
            if marker in ANSI.sub(b"", seen):
                return marker
    sys.exit("no answer from the board (right port? the app running?)")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="the board's USB serial port, e.g. /dev/ttyACM0")
    parser.add_argument("--no-follow", action="store_true", help="exit after loading instead of showing the output")
    parser.add_argument("profile", help="text file with the SoftSIM profile in hex")
    args = parser.parse_args()

    with open(args.profile, "rb") as f:
        profile = f.read().strip()
    if len(profile) > PROFILE_HEX_MAX or len(profile) % 2 or not re.fullmatch(rb"[0-9a-fA-F]+", profile):
        sys.exit("the file is not a SoftSIM profile in hex")

    fd = open_port(args.port)
    os.write(fd, b"\x03\r")  # Ctrl-C: cancel any half-typed command; the prompt follows
    wait_for(fd, (b"lte>",))
    os.write(fd, f"softsim load {len(profile)}\r".encode())
    wait_for(fd, (b"SoftSIM ready",))
    os.write(fd, profile + b"\n")
    if wait_for(fd, (b"SoftSIM profile loaded", b"SoftSIM profile rejected")) != b"SoftSIM profile loaded":
        sys.exit("the board rejected the profile")
    print("SoftSIM profile loaded", flush=True)
    if args.no_follow:
        return

    secret = profile.lower()[:32]
    pending = b""
    inputs = [fd, sys.stdin]
    try:
        while True:
            ready = select.select(inputs, [], [], 0.5)[0]
            if sys.stdin in ready:
                line = sys.stdin.readline()
                if line:
                    os.write(fd, line.rstrip("\n").encode() + b"\r")
                else:
                    inputs = [fd]  # no keyboard (stdin closed): only show the output
            if fd in ready:
                pending += read(fd, 0)
                *lines, pending = pending.split(b"\n")
                for raw in lines:
                    if secret in raw.lower():
                        raw = b"<profile hidden>"
                    print(raw.rstrip(b"\r").decode("utf-8", "replace"), flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
