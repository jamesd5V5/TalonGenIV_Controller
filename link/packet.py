"""Packet format on the radio line (comms switch lugs), found 2026-12-01.

The blue board does not send bare "U140X127..." text to the radio. Every ~108 ms it sends three
binary packets; the command frame is the payload of the third one:

    2A  LEN  0B 01  <4 bytes type>  02 02 01 20  01 01  <payload length, 2 bytes LE>
        <counter, 2 bytes BE>  <payload>  <CRC, 2 bytes BE>

- LEN counts every byte on the wire, from the 2A to the end of the CRC.
- The counter goes up by 1 per packet, shared by all three types.
- A 0x2A inside the packet (after LEN, before the CRC) is sent as 5C 2A. 0x5C alone is not escaped.
- CRC = CRC-16/XMODEM (poly 0x1021, init 0) over the wire bytes from LEN to the end of the payload.

Packet types seen (blue board -> radio), in this order every cycle:
    05 04 01 21   payload 21 00 80 FF 80 FF        (the drive axes X and Y again, see drive_payload)
    01 06 01 31   payload 02 80 FF 80 FF           (the arm axes J and K again, see arm_payload)
    94 04 01 07   payload "U001X127Y127J127K127A127B127C08D01E00004F0L127\\r\\n"

The 12-01 captures had X028/029 and 21 00 1E 9D (X=29) at rest because the drive dial was at its
slowest (creep, E bit 8192). The 12-04 captures at mid dial (logs/sniff_20261204_*) have no creep
bit and X at the stick's own rest (122..133: the OCU's turn stick drifts). In all 12 of those
captures each binary copy matched its text fields in every cycle.
"""

import re

COMMAND_TYPE = bytes.fromhex("94040107")
ARM_TYPE = bytes.fromhex("01060131")
DRIVE_TYPE = bytes.fromhex("05040121")
CYCLE = [DRIVE_TYPE, ARM_TYPE, COMMAND_TYPE]


def crc16_xmodem(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_packet(ptype: bytes, counter: int, payload: bytes) -> bytes:
    inner = (b"\x0b\x01" + ptype + b"\x02\x02\x01\x20\x01\x01" + len(payload).to_bytes(2, "little")
             + (counter & 0xFFFF).to_bytes(2, "big") + payload)
    inner = inner.replace(b"\x2a", b"\x5c\x2a")
    length = 1 + 1 + len(inner) + 2
    body = bytes([length]) + inner
    return b"\x2a" + body + crc16_xmodem(body).to_bytes(2, "big")


def _arm_pair(value: int) -> bytes:
    b = value + 1 if value < 128 else value      # 127 -> 0x80, 128 and up unchanged
    s = b + 127
    return bytes([b, s - 255 if s > 255 else s])


def arm_payload(j: int, k: int) -> bytes:
    """Payload of the `01 06 01 31` packet: the two arm axes again, as the OCU sends them.

    02 <J byte> <J check> <K byte> <K check>; at rest 02 80 FF 80 FF. Matches 629 of 630 captured
    cycles (logs/relay_20261201_174550.log, sniff_20261201_172916.log, sniff_20261201_150536.log).
    The command frame and this packet must agree, or the arm only twitches.
    """
    return b"\x02" + _arm_pair(j) + _arm_pair(k)


def drive_payload(x: int, y: int) -> bytes:
    """Payload of the `05 04 01 21` packet: 21 00 <X byte> <X check> <Y byte> <Y check>.

    Same pairs as arm_payload. Matched every cycle of the 12-04 captures (X 71..185, Y 71..255).
    Like the arm copy, it must agree with the command frame.
    """
    return b"\x21\x00" + _arm_pair(x) + _arm_pair(y)


def build_cycle(counter: int, command_frame: bytes) -> tuple[bytes, int]:
    """The three packets of one ~108 ms cycle. Returns (bytes, next counter)."""
    m = re.search(rb"X(\d{3})Y(\d{3})J(\d{3})K(\d{3})", command_frame)
    x, y, j, k = (int(v) for v in m.groups()) if m else (127, 127, 127, 127)
    out = b""
    for ptype in CYCLE:
        if ptype == COMMAND_TYPE:
            payload = command_frame
        elif ptype == ARM_TYPE:
            payload = arm_payload(j, k)
        else:
            payload = drive_payload(x, y)
        out += build_packet(ptype, counter, payload)
        counter += 1
    return out, counter


def split_packets(data: bytes) -> list[bytes]:
    """Find the packets with a good CRC in a raw capture."""
    found, i = [], data.find(b"\x2a")
    while 0 <= i < len(data) - 2:
        n = data[i + 1]
        p = data[i:i + n]
        if n >= 4 and len(p) == n and crc16_xmodem(p[1:-2]) == int.from_bytes(p[-2:], "big"):
            found.append(p)
            i += n
        else:
            i = data.find(b"\x2a", i + 1)
    return found


# ---- Other messages the blue board puts on the radio line (logs/sniff_20261201_161056_ocu-startup.log) ----

# Sent every 3 s, always these exact bytes, from power-on onwards (also mid-stream).
FIRE = bytes.fromhex("46495245 04C50900 0102FF03 01025003 07010000 00000063 0079A3")
FIRE_PERIOD_S = 3.0

# Text messages, no 2A envelope: inner header with counter 0000, payload STX text sum ETX
# (sum = byte sum of the text, mod 256). Sent about once a second in the first ~17 s after the
# OCU links (the first one just before the first packet cycle), not seen mid-stream.
STARTUP_TEXTS = [b"0001wglod;1;", b"0001wglod;1;", b"0001woout;1;"]
for _n in range(2, 9):
    STARTUP_TEXTS += [f"0001wglod;{_n};".encode(), b"0001woout;1;"]
STARTUP_TEXTS += [b"0001wglod;1;"]
STARTUP_TEXT_PERIOD_S = 1.0


def text_msg(text: bytes) -> bytes:
    payload = b"\x02" + text + bytes([sum(text) & 0xFF]) + b"\x03"
    return (b"\x0b\x01\x89\x04\x01\x0a\x0a\x0a\x01\x0a\x02\x01" + len(payload).to_bytes(2, "little")
            + b"\x00\x00" + payload)


class BootExtras:
    """The non-cycle messages of an OCU start-up, due at time t (seconds since start)."""

    def __init__(self):
        self.next_fire = 0.0
        self.next_text = 0.0
        self.texts = list(STARTUP_TEXTS)

    def due(self, t: float) -> bytes:
        out = b""
        if self.texts and t >= self.next_text:
            out += text_msg(self.texts.pop(0))
            self.next_text += STARTUP_TEXT_PERIOD_S
        if t >= self.next_fire:
            out += FIRE
            self.next_fire += FIRE_PERIOD_S
        return out
