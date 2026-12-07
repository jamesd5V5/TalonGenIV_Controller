"""Live, timestamped, labelled byte log of any serial port (python cli.py sniff COM5 --baud 38400).

Each distinct message gets a letter the first time it is seen and is printed in full, with ^^
under the bytes that changed; repeats print as one short line. Typed labels mark the log, so
moving one control at a time shows which bytes belong to it. Everything goes to logs/sniff_*.log.
"""

import argparse
import re
import threading
from datetime import datetime
from pathlib import Path

import sys

try:
    import serial
except ImportError:
    sys.exit("pyserial is required:  pip install pyserial")

from telemetry.common import LOG_DIR, hexs
from tools.scan import preview

MAX_CHUNK = 256  # force a line break if bytes never pause


def read_chunks(ser, gap_s: float, stop: threading.Event):
    """Yield byte chunks, splitting the stream wherever the line goes quiet for gap_s.

    Controllers usually send one message, pause, send the next, so each chunk is
    normally one message.
    """
    ser.timeout = gap_s
    buf = bytearray()
    while not stop.is_set():
        data = ser.read(max(1, ser.in_waiting))
        if data:
            buf += data
            if len(buf) >= MAX_CHUNK:
                yield bytes(buf)
                buf.clear()
        elif buf:
            yield bytes(buf)
            buf.clear()
    if buf:
        yield bytes(buf)


def msg_id(n: int) -> str:
    """0 -> A, 25 -> Z, 26 -> AA, 27 -> AB, ..."""
    out = ""
    n += 1
    while n:
        n, r = divmod(n - 1, 26)
        out = chr(65 + r) + out
    return out


class Sniffer:
    """Prints and logs chunks.

    Each distinct message gets a letter (A, B, C, ...) the first time it is seen
    and is printed in full. When an identical message comes again, only a short
    line is printed: "= A  (3x)". That works whether the repeat is right after
    it or comes back later after other messages. --all prints full bytes always.
    """

    def __init__(self, log_path: Path, show_all: bool):
        self.show_all = show_all
        self.lock = threading.Lock()
        self.log = open(log_path, "w", encoding="utf-8")
        self.ids: dict[str, dict[bytes, str]] = {}     # port -> message -> letter
        self.counts: dict[str, dict[str, int]] = {}    # port -> letter -> times seen
        self.last: dict[str, bytes] = {}               # port -> previous message
        self.last_new: dict[str, bytes] = {}           # port -> previous new message
        self.total: dict[str, int] = {}

    @staticmethod
    def now() -> str:
        return datetime.now().strftime("%H:%M:%S.%f")[:-3]

    def chunk(self, tag: str, data: bytes) -> None:
        ts = self.now()
        with self.lock:
            self.log.write(f"{ts} {tag} {hexs(data)}\n")
            self.total[tag] = self.total.get(tag, 0) + 1
            ids = self.ids.setdefault(tag, {})
            counts = self.counts.setdefault(tag, {})

            mid = ids.get(data)
            is_new = mid is None
            if is_new:
                mid = msg_id(len(ids))
                ids[data] = mid
            counts[mid] = counts.get(mid, 0) + 1
            prefix = f"{ts}  {tag:>6}  {mid:>3}  "

            if is_new or self.show_all:
                print(f"{prefix}{hexs(data)}   |{preview(data, MAX_CHUNK)}|")
                # Mark which bytes differ from the previous new message.
                prev = self.last_new.get(tag)
                if is_new and prev is not None and len(prev) == len(data):
                    marks = " ".join("^^" if a != b else "  " for a, b in zip(prev, data))
                    print(" " * len(prefix) + marks.rstrip())
                if is_new:
                    self.last_new[tag] = data
            else:
                in_row = self.last.get(tag) == data
                note = "again" if in_row else "back"
                print(f"{ts}  {tag:>6}  = {mid:<3} ({counts[mid]}x, {note})")
            self.last[tag] = data

    def label(self, text: str) -> None:
        ts = self.now()
        with self.lock:
            line = f"{ts} --- {text} ---"
            self.log.write(line + "\n")
            self.log.flush()
            print(line)

    def info(self, text: str) -> None:
        with self.lock:
            self.log.write(f"# {text}\n")
            print(text)

    def summary(self, tag: str) -> str:
        counts = self.counts.get(tag, {})
        top = sorted(counts.items(), key=lambda kv: -kv[1])
        repeated = [f"{m} {c}x" for m, c in top if c > 1]
        return (f"{self.total.get(tag, 0)} messages, {len(counts)} distinct"
                + (f"; repeated: {', '.join(repeated[:10])}" if repeated else ""))

    def close(self) -> None:
        with self.lock:
            self.log.close()


def reader_thread(ser, tag: str, sniffer: Sniffer, gap_s: float, stop: threading.Event):
    try:
        for data in read_chunks(ser, gap_s, stop):
            sniffer.chunk(tag, data)
    except serial.SerialException as e:
        sniffer.info(f"!! {tag} stopped: {e}")


def run(args: argparse.Namespace) -> None:
    ports = [args.port] + ([args.port2] if args.port2 else [])
    opened = []
    try:
        for p in ports:
            opened.append(serial.Serial(p, args.baud, bytesize=8, parity="N",
                                        stopbits=1, timeout=0.02))
    except serial.SerialException as e:
        for s in opened:
            s.close()
        sys.exit(f"Could not open port: {e}")

    log_dir = LOG_DIR
    log_dir.mkdir(exist_ok=True)
    name = ""
    if args.name:
        name = "_" + re.sub(r"[^A-Za-z0-9_-]+", "-", args.name.strip()).strip("-")
    log_path = log_dir / f"sniff_{datetime.now():%Y%m%d_%H%M%S}{name}.log"
    sniffer = Sniffer(log_path, args.all)
    if args.name:
        sniffer.info(f"Session: {args.name}")

    sniffer.info(f"Sniffing {', '.join(ports)} at {args.baud} 8N1, gap {args.gap} ms, "
                 f"{'showing every message in full' if args.all else 'new messages in full, repeats as = A (Nx)'}")
    sniffer.info(f"Logging everything to {log_path}")
    print("Type a label and press Enter to mark the log (e.g. 'drive forward').")
    print("Type q and Enter, or press Ctrl+C, to stop.\n")

    stop = threading.Event()
    threads = []
    for s in opened:
        s.reset_input_buffer()
        t = threading.Thread(target=reader_thread,
                             args=(s, s.port, sniffer, args.gap / 1000, stop), daemon=True)
        t.start()
        threads.append(t)

    try:
        while True:
            line = input().strip()
            if line.lower() in ("q", "quit", "exit"):
                break
            if line:
                sniffer.label(line)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop.set()
        for t in threads:
            t.join(timeout=1)
        for s in opened:
            s.close()
        print("\nSummary:")
        for tag in ports:
            print(f"  {tag}: {sniffer.summary(tag)}")
        print(f"  Log: {log_path}")
        sniffer.close()
