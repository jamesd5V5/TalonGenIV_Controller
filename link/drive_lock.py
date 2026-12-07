"""Reference for the ESP32's boot drive lock (esp32/ocu_passthrough): hold the OCU's turn at centre.

The OCU's drive puck reads off centre after power-up until the stick is moved: 2026-11-24 it sent
X082 from the first frame and X039 from link-up, and the robot turned left on its own until the
handle was touched (docs/COMMAND_MAP.md "Power-up behaviour"). The 12-01 captures' "X029 at
rest" was the same stuck value; with a working puck X rests at ~127 at every dial (12-04).

So the ESP32, until the drive stick has read centred once since the OCU linked, rewrites X to 127
in the OCU's packets: the ASCII frame and the binary copy, then escape, LEN and CRC again. This
module is the same rewrite in Python, tested against the captures; tools/gen_drive_lock_vectors.py
turns it into test vectors the ESP32 checks at boot.
"""

import re

from link.packet import COMMAND_TYPE, DRIVE_TYPE, _arm_pair, crc16_xmodem

CENTRE = _arm_pair(127)          # 80 FF


def _unescape(body: bytes) -> bytes:
    return body.replace(b"\x5c\x2a", b"\x2a")


def _rebuild(inner: bytes) -> bytes:
    escaped = inner.replace(b"\x2a", b"\x5c\x2a")
    body = bytes([1 + 1 + len(escaped) + 2]) + escaped
    return b"\x2a" + body + crc16_xmodem(body).to_bytes(2, "big")


def centre_x(burst: bytes) -> bytes:
    """The burst with X at 127 in every drive and command packet. Everything else unchanged."""
    out, i = bytearray(), 0
    while i < len(burst):
        if burst[i] == 0x2A and i + 1 < len(burst):
            n = burst[i + 1]
            p = burst[i:i + n]
            if n >= 20 and len(p) == n and crc16_xmodem(p[1:-2]) == int.from_bytes(p[-2:], "big"):
                inner = bytearray(_unescape(p[2:-2]))
                ptype = bytes(inner[2:6])
                if ptype == DRIVE_TYPE and len(inner) >= 22:
                    inner[18:20] = CENTRE                      # payload: 21 00 <X pair> <Y pair>
                    out += _rebuild(bytes(inner))
                elif ptype == COMMAND_TYPE:
                    out += _rebuild(re.sub(rb"(U\d{3}X)\d{3}", rb"\g<1>127", bytes(inner), count=1))
                else:
                    out += p
                i += n
                continue
        out.append(burst[i])
        i += 1
    return bytes(out)


def burst_x(burst: bytes) -> int | None:
    """X in the burst's last command frame, or None."""
    found = re.findall(rb"U\d{3}X(\d{3})Y", _unescape(burst))
    return int(found[-1]) if found else None
