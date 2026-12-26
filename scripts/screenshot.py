# SPDX-License-Identifier: AGPL-3.0-or-later
"""Save the Cardputer's screen as a PNG on this computer, over USB. It works during a scan too, and does not stop it.

Usage: python3 scripts/screenshot.py --port /dev/ttyACM0 [picture.png]

Without a name: shot-<date>-<time>.png (UTC) in this folder. No other program may have the port open.
Linux and macOS.
"""

import argparse
import base64
import sys
import os
import time

from load_sim import open_port, read

BEGIN, END = b"-----BEGIN PNG-----", b"-----END PNG-----"


def picture(text):
    """The PNG in the board's output, None while it is not whole."""
    start = text.find(BEGIN)
    end = text.find(END, start)
    if start < 0 or end < 0:
        return None
    png = base64.b64decode(b"".join(text[start + len(BEGIN):end].split()), validate=True)
    if not png.startswith(b"\x89PNG") or not png.endswith(b"IEND\xaeB`\x82"):
        raise ValueError("not a whole PNG")
    return png


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="the board's USB serial port, e.g. /dev/ttyACM0")
    parser.add_argument("--timeout", type=float, default=30, help="seconds; a scan answers between two groups of points")
    parser.add_argument("file", nargs="?", help="where to save it")
    args = parser.parse_args()

    fd = open_port(args.port)
    while read(fd, 0.2):  # what waited there
        pass
    os.write(fd, b"\nscreenshot\n")
    text, png, end = b"", None, time.monotonic() + args.timeout
    while png is None and time.monotonic() < end:
        text += read(fd, 0.2)
        try:
            png = picture(text)
        except ValueError as e:
            sys.exit(f"the picture arrived damaged ({e}): try again")
    os.close(fd)
    if png is None:
        sys.exit("no picture from the board (right port? a build with `screenshot`?)")
    name = args.file or time.strftime("shot-%y%m%d-%H%M%S.png", time.gmtime())
    with open(name, "wb") as f:
        f.write(png)
    print(name)


if __name__ == "__main__":
    main()
