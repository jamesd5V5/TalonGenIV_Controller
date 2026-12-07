"""Live table of Telemetry fields, updated in place (python cli.py fields COM5).

Also holds parse_frame(), which splits one "$2001a0b00000...W256" frame into fields;
lcd_view uses it too.
"""

import argparse
import re
import sys
import time
from datetime import datetime

import serial

from .common import LOG_DIR, hexs

HILITE_S = 1.5  # a field stays highlighted this long after it changes


def parse_frame(line: bytes, plain: bool = False):
    """Split one Telemetry frame into [(key, value), ...], or None if it is not a frame.

    Format: "$" + header digits, then letter-tagged fields with the value after
    the tag: "$2001a0b00000c00000d288...W256". The header is key "$".
    Repeated letters get "#2", "#3".

    plain=True also accepts frames that start straight with a field letter, like
    the OCU command frames on Telemetry pin 2 ("U140X127Y127...L127").
    """
    text = line.decode("ascii", errors="replace").strip()
    if text.startswith("$"):
        key, rest = "$", text[1:]
    elif plain and text[:1].isascii() and text[:1].isalpha():
        key, rest = text[0], text[1:]
    else:
        return None
    fields, seen = [], {key: 1}
    value = ""
    for ch in rest:
        if ch.isascii() and ch.isalpha():
            fields.append((key, value))
            seen[ch] = seen.get(ch, 0) + 1
            key = ch if seen[ch] == 1 else f"{ch}#{seen[ch]}"
            value = ""
        else:
            value += ch
    fields.append((key, value))
    return fields


def as_number(v: str):
    try:
        return float(v)
    except ValueError:
        return None


def fmt_num(n) -> str:
    if n is None:
        return ""
    return str(int(n)) if n == int(n) else f"{n:g}"


class FieldStat:
    """Current, first, min and max value of one field, and when it last changed."""

    def __init__(self, value: str):
        self.value = value
        self.reset()

    def update(self, value: str, t: float) -> None:
        if value != self.value:
            self.value = value
            self.changes += 1
            self.changed_at = t
        n = as_number(value)
        if n is not None:
            self.lo = n if self.lo is None else min(self.lo, n)
            self.hi = n if self.hi is None else max(self.hi, n)

    def reset(self) -> None:
        self.first = self.value
        self.changes = 0
        self.changed_at = None
        self.lo = self.hi = as_number(self.value)


def read_key():
    """Return one pressed key (lower case), or None. Windows console only."""
    try:
        import msvcrt
    except ImportError:
        return None
    if not msvcrt.kbhit():
        return None
    ch = msvcrt.getwch()
    if ch in ("\x00", "\xe0"):  # arrow / function key: skip its second code
        msvcrt.getwch()
        return None
    return ch.lower()


def run(args: argparse.Namespace) -> None:
    import os
    os.system("")  # turns on ANSI escape codes in the Windows console

    try:
        ser = serial.Serial(args.port, args.baud, bytesize=8, parity="N",
                            stopbits=1, timeout=0.05)
    except serial.SerialException as e:
        sys.exit(f"Could not open port: {e}")

    # Same log format as sniff, so `cli.py decode` can read it.
    log_dir = LOG_DIR
    log_dir.mkdir(exist_ok=True)
    name = "_fields"
    if args.name:
        name += "_" + re.sub(r"[^A-Za-z0-9_-]+", "-", args.name.strip()).strip("-")
    log_path = log_dir / f"sniff_{datetime.now():%Y%m%d_%H%M%S}{name}.log"
    log = open(log_path, "w", encoding="utf-8")
    log.write(f"# fields view, {args.port} at {args.baud} 8N1, one line per frame\n")
    if args.name:
        log.write(f"# Session: {args.name}\n")

    stats: dict[str, FieldStat] = {}
    order: list[str] = []
    buf = bytearray()
    frames = bad = marks = 0
    last_mark = ""
    frame_times: list[float] = []
    start = time.time()

    def now_str() -> str:
        return datetime.now().strftime("%H:%M:%S.%f")[:-3]

    def draw() -> None:
        t = time.time()
        rate = sum(1 for x in frame_times if t - x < 3) / 3 if t - start > 3 else 0.0
        out = ["\x1b[H"]
        out.append(f"Fields  {args.port} {args.baud} 8N1   frames {frames}  bad {bad}  "
                   f"{rate:.1f}/s   {datetime.now():%H:%M:%S}")
        out.append(f"Log: {log_path.name}   last mark: {last_mark or '-'}")
        out.append("Keys: m or space = drop a mark   r = reset first/min/max   q = quit")
        out.append("")
        out.append(f"{'field':<6} {'value':>12} {'first':>12} {'min':>10} {'max':>10} "
                   f"{'changes':>7}  last change")
        out.append("-" * 76)
        for k in order:
            st = stats[k]
            if st.changed_at is None:
                ago, color, end = "", "", ""
            else:
                ago = f"{t - st.changed_at:5.1f} s ago"
                # black on yellow right after a change, yellow text after that
                color = "\x1b[30;43m" if t - st.changed_at < HILITE_S else "\x1b[33m"
                end = "\x1b[0m"
            out.append(f"{color}{k:<6} {st.value:>12} {st.first:>12} {fmt_num(st.lo):>10} "
                       f"{fmt_num(st.hi):>10} {st.changes:>7}  {ago}{end}")
        if not order:
            out.append("Waiting for frames ...")
        sys.stdout.write("\x1b[K\n".join(out) + "\x1b[K\x1b[J")
        sys.stdout.flush()

    sys.stdout.write("\x1b[2J\x1b[?25l")  # clear screen, hide cursor
    last_draw = 0.0
    try:
        ser.reset_input_buffer()
        while True:
            data = ser.read(max(1, ser.in_waiting))
            dirty = False
            if data:
                buf += data
                while b"\n" in buf:
                    line, _, rest = bytes(buf).partition(b"\n")
                    buf = bytearray(rest)
                    raw = line + b"\n"
                    log.write(f"{now_str()} {args.port} {hexs(raw)}\n")
                    fields = parse_frame(line, plain=True)
                    if fields is None:
                        bad += 1
                        continue
                    t = time.time()
                    frames += 1
                    frame_times.append(t)
                    frame_times[:] = [x for x in frame_times if t - x < 5]
                    for k, v in fields:
                        if k in stats:
                            stats[k].update(v, t)
                        else:
                            stats[k] = FieldStat(v)
                            order.append(k)
                    dirty = True
                if len(buf) > 1024:  # no line end for a long time: log and drop it
                    log.write(f"{now_str()} {args.port} {hexs(bytes(buf))}\n")
                    buf.clear()
                    bad += 1

            key = read_key()
            if key == "q":
                break
            if key in ("m", " "):
                marks += 1
                last_mark = f"mark {marks} at {now_str()}"
                log.write(f"{now_str()} --- mark {marks} ---\n")
                log.flush()
                dirty = True
            elif key == "r":
                for st in stats.values():
                    st.reset()
                log.write(f"# {now_str()} reset first/min/max\n")
                dirty = True

            t = time.time()
            if dirty or t - last_draw > 0.25:  # also redraw so "s ago" keeps ticking
                draw()
                last_draw = t
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        log.close()
        sys.stdout.write("\x1b[0m\x1b[?25h\n")
        print(f"{frames} frames, {bad} bad, {marks} marks. Log: {log_path}")
        changed = [k for k in order if stats[k].changes]
        if changed:
            print("Fields that changed:")
            for k in changed:
                st = stats[k]
                print(f"  {k:<5} {st.changes:>4} changes, min {fmt_num(st.lo)}, max {fmt_num(st.hi)}")
