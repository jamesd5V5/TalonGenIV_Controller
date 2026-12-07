"""Decode saved Telemetry logs into fields (python cli.py decode ...).

Frames look like "$2001a0b00000c00000d288...W256": a one-letter tag, then its
value. Repeated tags get "#2", "#3".

Usage:
  python cli.py decode                          latest logs/sniff_*.log
  python cli.py decode logs/sniff_X.log         one or more specific logs
  python cli.py decode --all                    every sniff log, in order
Options:
  --changes    per frame, only print fields that changed since the last frame
  --clean      skip frames with non-ASCII bytes
  --merge 200  ms: chunks closer than this are joined into one frame. Use
               --merge 0 for fields/lcd logs (already one line per frame)

Output:
  1. One line per frame: time, current label or mark, fields. A * marks a
     field whose value changed since the previous frame.
  2. A summary per field: every value seen (with count), and the labels that
     were active when the value changed.

Field meanings: docs/TELEMETRY_MAP.md.
"""
import argparse
import glob
import sys
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path

from .common import LOG_DIR


def read_bursts(path: Path, merge_s: float):
    """Yield (time_str, label, bytes) for each burst in a sniff log."""
    bursts = []
    label = ""
    last_t = None
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.rstrip("\n")
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        try:
            t = datetime.strptime(parts[0], "%H:%M:%S.%f")
        except ValueError:
            continue
        if len(parts) > 1 and parts[1] == "---":
            label = " ".join(parts[2:-1]) if parts[-1] == "---" else " ".join(parts[2:])
            continue
        try:
            data = bytes.fromhex("".join(parts[2:]))
        except ValueError:
            continue
        if bursts and last_t is not None and (t - last_t).total_seconds() < merge_s:
            bursts[-1][2] += data
        else:
            bursts.append([parts[0], label, bytearray(data)])
        last_t = t
    return [(ts, lab, bytes(d)) for ts, lab, d in bursts]


def is_tag(b: int) -> bool:
    return (65 <= b <= 90) or (97 <= b <= 122)


def parse(data: bytes):
    """Split a burst into (fields, tail, corrupt). Tag first, then its value: "W256" -> W = 256.

    tail: non-printable bytes at the very end (e.g. CD CA, maybe a checksum).
    Text before the first tag is kept as a pseudo-field "(start)".
    """
    end = len(data)
    while end > 0 and not (32 <= data[end - 1] < 127):
        end -= 1
    body, tail = data[:end], data[end:]
    corrupt = any(b >= 0x80 or b < 0x20 for b in body)

    fields = []
    seen = Counter()

    def key_for(tag: str) -> str:
        seen[tag] += 1
        return tag if seen[tag] == 1 else f"{tag}#{seen[tag]}"

    value = bytearray()
    cur_key = "(start)"
    for b in body:
        if is_tag(b):
            if cur_key != "(start)" or value:
                fields.append((cur_key, show(value)))
            cur_key = key_for(chr(b))
            value = bytearray()
        else:
            value.append(b)
    fields.append((cur_key, show(value)))
    return fields, tail, corrupt


def show(v: bytes) -> str:
    return "".join(chr(b) if 32 <= b < 127 else f"\\x{b:02x}" for b in v)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(prog="cli.py decode", description=__doc__.splitlines()[0])
    ap.add_argument("logs", nargs="*", help="sniff log files (default: latest)")
    ap.add_argument("--all", action="store_true", help="use every logs/sniff_*.log")
    ap.add_argument("--clean", action="store_true", help="skip bursts with non-ASCII bytes")
    ap.add_argument("--changes", action="store_true", help="only print changed fields")
    ap.add_argument("--merge", type=float, default=200.0, help="ms to join chunks (default 200)")
    args = ap.parse_args(argv)

    if args.logs:
        paths = [Path(p) for p in args.logs]
    else:
        found = sorted(glob.glob(str(LOG_DIR / "sniff_*.log")))
        if not found:
            sys.exit("No logs/sniff_*.log files found.")
        paths = [Path(p) for p in (found if args.all else found[-1:])]

    values = defaultdict(Counter)        # key -> Counter(value)
    change_labels = defaultdict(Counter)  # key -> Counter(label at change)
    order = []                            # field keys in first-seen order
    prev = None
    n_total = n_skipped = 0

    for path in paths:
        print(f"===== {path.name}")
        prev = None  # don't compare across separate sessions
        for ts, label, data in read_bursts(path, args.merge / 1000):
            n_total += 1
            fields, tail, corrupt = parse(data)
            if args.clean and corrupt:
                n_skipped += 1
                continue
            cur = dict(fields)
            for k, _ in fields:
                if k not in order:
                    order.append(k)
            out = []
            for k, v in fields:
                values[k][v] += 1
                changed = prev is not None and k in prev and prev[k] != v
                if changed:
                    change_labels[k][label or "(no label)"] += 1
                if args.changes and not changed:
                    continue
                out.append(f"{k}={v}{'*' if changed else ''}")
            flag = " !corrupt" if corrupt else ""
            lab = f"[{label[:16]}]" if label else ""
            print(f"{ts} {len(data):3d}B {lab:18} {' '.join(out) or '(no change)'}"
                  f"  tail={tail.hex(' ')}{flag}")
            prev = cur

    print(f"\n===== Field summary ({n_total} bursts"
          f"{f', {n_skipped} corrupt skipped' if n_skipped else ''})")
    print(f"{'field':8} {'#vals':>5}  values (count)   | labels when it changed")
    for k in order:
        vals = values[k]
        vs = ", ".join(f"{v or '_'}({c})" for v, c in vals.most_common(8))
        if len(vals) > 8:
            vs += ", ..."
        ch = ", ".join(f"{l}({c})" for l, c in change_labels[k].most_common(4))
        print(f"{k:8} {len(vals):5d}  {vs:40} | {ch}")
    print("\n_ = empty value. Fields with 1 value never changed.")


if __name__ == "__main__":
    main()
