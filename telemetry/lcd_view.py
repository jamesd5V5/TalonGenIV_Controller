"""Pixel LCD window that redraws the OCU screen from Telemetry fields, live.

python cli.py lcd COM5                               live, from the Telemetry DB9 (pin 3 -> adapter pin 2)
python cli.py lcd --replay logs/sniff_X.log          play back a sniff/fields log
python cli.py lcd --replay logs/sniff_X.log --speed 4

Layout copies the OCU LCD (128 x 64 pixels):
  top        T:<total>M   TM:<trip>M            B / V battery bars
  left       robot seen from above, N needle points north, heading + compass letters
  middle     robot seen from the front, leans with roll, roll value
  right      robot seen from the side with the arm, leans with pitch, pitch value

Field map used (see docs/TELEMETRY_MAP.md):
  b total distance   c trip distance   d battery voltage x10   e heading
  f pitch (+ nose up)   g roll (+ right side up)   h lower arm angle   i elbow angle

Arm drawing: lower arm at (180 - h) degrees up from forward, upper arm at
(180 - h - i), set by checking against the real LCD. See ARM_* below.
The B bar (OCU battery) is not in the telemetry, so it is drawn as empty outlines.
"""

import math
import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path

from .common import LOG_DIR, hexs

W, H = 128, 64          # LCD pixels
SCALE = 6               # screen pixels per LCD pixel (5 lit + 1 gap)
NO_DATA_S = 2.0         # show "NO INFO. BACK" after this long without a frame

ON = "#1c2a22"
OFF = "#a7c9a0"
GRID = "#9cbe95"

ARM_LOWER_LEN = 11
ARM_UPPER_LEN = 13
# Arm angles in degrees up from forward (screen left). Checked against the real LCD
# on 2026-11-23: both arms move the opposite way to h and i, so:
#   lower arm = 180 - h,   upper arm = 180 - (h + i)
ARM_LOWER_FLIP = True
ARM_UPPER_FLIP = True
# V bar: 4 segments like the OCU. Calibration points (d, segments shown on the real LCD),
# read by eye on 2026-11-23. The bar is interpolated between points and extended past
# the ends with the nearest slope. Add a point whenever you can read the OCU bar
# clearly (especially a full battery), to make it match better.
V_SEGS = 4
V_CAL = [(288, 1.0), (308, 1.25)]

# 3x5 pixel font
FONT = {
    "0": ["111", "101", "101", "101", "111"], "1": ["010", "110", "010", "010", "111"],
    "2": ["111", "001", "111", "100", "111"], "3": ["111", "001", "111", "001", "111"],
    "4": ["101", "101", "111", "001", "001"], "5": ["111", "100", "111", "001", "111"],
    "6": ["111", "100", "111", "101", "111"], "7": ["111", "001", "010", "010", "010"],
    "8": ["111", "101", "111", "101", "111"], "9": ["111", "101", "111", "001", "111"],
    "A": ["010", "101", "111", "101", "101"], "B": ["110", "101", "110", "101", "110"],
    "C": ["011", "100", "100", "100", "011"], "D": ["110", "101", "101", "101", "110"],
    "E": ["111", "100", "110", "100", "111"], "F": ["111", "100", "110", "100", "100"],
    "I": ["111", "010", "010", "010", "111"], "K": ["101", "101", "110", "101", "101"],
    "M": ["101", "111", "111", "101", "101"], "N": ["110", "101", "101", "101", "101"],
    "O": ["111", "101", "101", "101", "111"], "R": ["110", "101", "110", "101", "101"],
    "S": ["011", "100", "010", "001", "110"], "T": ["111", "010", "010", "010", "010"],
    "V": ["101", "101", "101", "101", "010"], "W": ["101", "101", "111", "111", "101"],
    ":": ["000", "010", "000", "010", "000"], ".": ["000", "000", "000", "000", "010"],
    "-": ["000", "000", "111", "000", "000"], "?": ["111", "001", "010", "000", "010"],
    " ": ["000", "000", "000", "000", "000"],
}

COMPASS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]


# --------------------------------------------------------------------------- drawing

class Screen:
    """1-bit 128x64 frame buffer with simple drawing calls."""

    def __init__(self):
        self.px = [[False] * W for _ in range(H)]

    def clear(self):
        for row in self.px:
            row[:] = [False] * W

    def pset(self, x, y):
        x, y = int(round(x)), int(round(y))
        if 0 <= x < W and 0 <= y < H:
            self.px[y][x] = True

    def line(self, x0, y0, x1, y1, dotted=False):
        x0, y0, x1, y1 = (int(round(v)) for v in (x0, y0, x1, y1))
        dx, dy = abs(x1 - x0), -abs(y1 - y0)
        sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
        err, n = dx + dy, 0
        while True:
            if not dotted or n % 2 == 0:
                self.pset(x0, y0)
            n += 1
            if x0 == x1 and y0 == y1:
                return
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x0 += sx
            if e2 <= dx:
                err += dx
                y0 += sy

    def poly(self, pts, closed=True):
        for a, b in zip(pts, pts[1:] + (pts[:1] if closed else [])):
            self.line(*a, *b)

    def circle(self, cx, cy, r):
        for k in range(max(12, int(r * 8))):
            a = 2 * math.pi * k / max(12, int(r * 8))
            self.pset(cx + r * math.cos(a), cy + r * math.sin(a))

    def text(self, x, y, s):
        for ch in s.upper():
            glyph = FONT.get(ch, FONT["?"])
            for r, bits in enumerate(glyph):
                for c, b in enumerate(bits):
                    if b == "1":
                        self.pset(x + c, y + r)
            x += 4

    @staticmethod
    def text_width(s):
        return len(s) * 4 - 1


def rot(pts, cx, cy, deg):
    """Rotate points (relative to cx, cy) counterclockwise on screen by deg, return absolute."""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return [(cx + x * c + y * s, cy - x * s + y * c) for x, y in pts]


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def track_block(scr, x0, y0, x1, y1, cx, cy, deg, cleat_step=2):
    """Track drawn as a box with cleat lines across it, rotated about (cx, cy)."""
    scr.poly(rot(rect(x0, y0, x1, y1), cx, cy, deg))
    y = y0 + cleat_step
    while y < y1:
        a, b = rot([(x0, y), (x1, y)], cx, cy, deg)
        scr.line(*a, *b)
        y += cleat_step


# --------------------------------------------------------------------------- panels

def num3(v):
    """Format like the OCU: 005, -04."""
    try:
        n = int(round(float(v)))
    except (TypeError, ValueError):
        return "---"
    return f"{n:03d}" if n >= 0 else f"-{abs(n):02d}"


def to_int(v, default=0):
    try:
        return int(round(float(v)))
    except (TypeError, ValueError):
        return default


def draw_top_view(scr, heading):
    """Left: robot from above (front up), N needle rotates with heading."""
    cx, cy = 22, 36
    # tracks and body
    track_block(scr, -9, -10, -5, 10, cx, cy, 0)
    track_block(scr, 5, -10, 9, 10, cx, cy, 0)
    scr.poly(rot(rect(-5, -6, 5, 7), cx, cy, 0))
    scr.poly(rot([(-3, 5), (0, -8), (3, 5)], cx, cy, 0), closed=False)  # arm seen from above
    # north needle: robot faces up, so north is heading degrees counterclockwise from up
    a = math.radians(heading)
    ux, uy = -math.sin(a), -math.cos(a)
    scr.line(cx - ux * 16, cy - uy * 16, cx + ux * 16, cy + uy * 16, dotted=True)
    scr.line(cx + ux * 11, cy + uy * 11, cx + ux * 16, cy + uy * 16)  # solid north end
    nx, ny = cx + ux * 20, cy + uy * 19
    scr.text(nx - 1, ny - 2, "N")
    label = f"{heading:03d}{COMPASS[int((heading % 360) / 45 + 0.5) % 8]}"
    scr.text(3, 58, label)


def draw_front_view(scr, roll):
    """Middle: robot from the front, leans with roll (+ = right side up)."""
    cx, cy = 63, 40
    for x0 in (-13, 7):
        track_block(scr, x0, -5, x0 + 6, 5, cx, cy, roll)
    scr.line(*rot([(-7, -1)], cx, cy, roll)[0], *rot([(7, -1)], cx, cy, roll)[0])
    scr.line(*rot([(-7, 2)], cx, cy, roll)[0], *rot([(7, 2)], cx, cy, roll)[0])
    s = num3(roll)
    scr.text(cx - Screen.text_width(s) // 2, 55, s)


def draw_side_view(scr, pitch, lower, elbow):
    """Right: robot from the side (front = left), arm from h/i, leans with pitch."""
    cx, cy = 102, 44
    deg = -pitch  # nose (left) up = clockwise on screen
    # track loop: two wheels joined top and bottom
    scr.circle(*rot([(-9, 0)], cx, cy, deg)[0], 4)
    scr.circle(*rot([(9, 0)], cx, cy, deg)[0], 4)
    for p in rot([(-9, 0), (9, 0)], cx, cy, deg):
        scr.pset(*p)
    scr.line(*rot([(-9, -4)], cx, cy, deg)[0], *rot([(9, -4)], cx, cy, deg)[0])
    scr.line(*rot([(-9, 4)], cx, cy, deg)[0], *rot([(9, 4)], cx, cy, deg)[0])
    # arm: shoulder on top of the track, angles measured up from forward (screen left)
    sx, sy = -3, -4
    lower_deg = 180 - lower if ARM_LOWER_FLIP else lower
    upper_deg = lower + elbow - 180
    if ARM_UPPER_FLIP:
        upper_deg = -upper_deg
    a1 = math.radians(lower_deg)
    ex, ey = sx - ARM_LOWER_LEN * math.cos(a1), sy - ARM_LOWER_LEN * math.sin(a1)
    a2 = math.radians(upper_deg)
    gx, gy = ex - ARM_UPPER_LEN * math.cos(a2), ey - ARM_UPPER_LEN * math.sin(a2)
    arm = rot([(sx, sy), (ex, ey), (gx, gy)], cx, cy, deg)
    scr.line(*arm[0], *arm[1])
    scr.line(*arm[1], *arm[2])
    g = arm[2]  # gripper: small x
    for d in (-1, 1):
        scr.pset(g[0] + d, g[1] + d)
        scr.pset(g[0] + d, g[1] - d)
    s = num3(pitch)
    scr.text(cx - Screen.text_width(s) // 2, 56, s)


def v_segments(d):
    """V bar segments for a d value, interpolated from V_CAL."""
    pts = sorted(V_CAL)
    if len(pts) == 1:
        return pts[0][1]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if d <= x1:
            break  # inside this pair, or below the first point (uses the first slope)
    return y0 + (d - x0) * (y1 - y0) / (x1 - x0)


def draw_bars(scr, volts_x10):
    """Top right: B (OCU battery: not in the telemetry, so drawn as empty outlines)
    and V (vehicle battery from d), 4 segments each like the OCU."""
    for col, x in (("B", 113), ("V", 120)):
        fill = 0.0  # in segments, can be fractional (1.5 = one full + half of the next)
        if col == "V" and volts_x10 is not None:
            fill = max(0.0, min(float(V_SEGS), v_segments(volts_x10)))
        for k in range(V_SEGS):
            y = 15 - k * 4  # segment k covers y .. y+2, bottom one first
            rows = round(max(0.0, min(1.0, fill - k)) * 3)  # 0-3 rows lit, from the bottom
            if rows:
                for yy in range(y + 3 - rows, y + 3):
                    scr.line(x, yy, x + 3, yy)
            elif col == "B":
                scr.poly(rect(x, y, x + 3, y + 2))
        scr.text(x, 20, col)


def render(scr, f, stale):
    scr.clear()
    total, trip = to_int(f.get("b")), to_int(f.get("c"))
    scr.text(2, 8, f"T:{total}M")
    if stale:
        msg = "NO INFO. BACK"
        scr.text((W - Screen.text_width(msg)) // 2, 1, msg)
    else:
        s = f"TM:{trip}M"
        scr.text((W - Screen.text_width(s)) // 2 - 4, 2, s)
    d = f.get("d")
    draw_bars(scr, to_int(d) if d is not None and not stale else None)
    draw_top_view(scr, to_int(f.get("e")) % 360)
    draw_front_view(scr, to_int(f.get("g")))
    draw_side_view(scr, to_int(f.get("f")), to_int(f.get("h"), 90), to_int(f.get("i"), 90))


# --------------------------------------------------------------------------- data sources

def serial_source(port, baud, out: queue.Queue, stop: threading.Event, log_path: Path):
    import serial  # pyserial
    try:
        ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=0.1)
    except serial.SerialException as e:
        out.put(("error", str(e)))
        return
    buf = bytearray()
    with ser, open(log_path, "w", encoding="utf-8") as log:
        log.write(f"# lcd view, {port} at {baud} 8N1, one line per frame\n")
        ser.reset_input_buffer()
        while not stop.is_set():
            try:
                data = ser.read(max(1, ser.in_waiting))
            except serial.SerialException as e:
                out.put(("error", str(e)))
                return
            buf += data
            while b"\n" in buf:
                line, _, rest = bytes(buf).partition(b"\n")
                buf = bytearray(rest)
                raw = line + b"\n"
                log.write(f"{datetime.now():%H:%M:%S.%f}"[:-3] + f" {port} {hexs(raw)}\n")
                out.put(("frame", line))
            if len(buf) > 1024:
                buf.clear()


def replay_source(path, speed, out: queue.Queue, stop: threading.Event):
    """Play back the frames in a sniff/fields log with their original timing."""
    stream, events = bytearray(), []
    for line in open(path, encoding="utf-8", errors="replace"):
        parts = line.split()
        if len(parts) < 3 or parts[1] == "---" or line.startswith("#"):
            continue
        try:
            t = datetime.strptime(parts[0], "%H:%M:%S.%f")
            data = bytes.fromhex("".join(parts[2:]))
        except ValueError:
            continue
        stream += data
        while b"\n" in stream:
            frame, _, rest = bytes(stream).partition(b"\n")
            stream = bytearray(rest)
            events.append((t, frame))
    if not events:
        out.put(("error", f"no frames in {path}"))
        return
    t0, start = events[0][0], time.time()
    for t, frame in events:
        wait = (t - t0).total_seconds() / speed - (time.time() - start)
        if wait > 0 and stop.wait(wait):
            return
        out.put(("frame", frame))
    out.put(("done", f"replay finished ({len(events)} frames)"))


# --------------------------------------------------------------------------- speed

class SpeedEstimator:
    """Robot speed from the distance counter b, which only counts whole metres.

    Speed = 1 m / time between the last two steps of b. If b then stops counting,
    the estimate falls (1 m / time since the last step) and reads 0 after STOP_S.
    """

    STOP_S = 8.0

    def __init__(self):
        self.last_b = None
        self.steps = []  # times when b went up, newest last

    def update(self, b, t):
        if b is None:
            return
        if self.last_b is None or b < self.last_b:  # first frame, or counter restarted
            self.last_b, self.steps = b, []
            return
        if b > self.last_b:
            # one entry per metre, so a jump of 2 counts as two steps at the same time
            self.steps.extend([t] * (b - self.last_b))
            self.steps = self.steps[-3:]
            self.last_b = b

    def mps(self, now):
        """Metres per second, or None while there is not enough data yet."""
        if not self.steps:
            return None if self.last_b is None else 0.0
        since = now - self.steps[-1]
        if since > self.STOP_S:
            return 0.0
        if len(self.steps) < 2:
            return None
        n = len(self.steps) - 1
        interval = (self.steps[-1] - self.steps[0]) / n  # average time per metre
        return 1.0 / max(interval, since, 0.2)


# --------------------------------------------------------------------------- window

class LcdWindow:
    """The LCD and its readout, packed into parent (a window, or a panel with title=None)."""

    def __init__(self, parent, title=None, scale=SCALE):
        from .fields import parse_frame
        self.parse_frame = parse_frame
        self.root = parent
        self.scale = scale
        if title:
            parent.title(title)
        parent.configure(bg="#111")
        self.img = tk.PhotoImage(width=W * scale, height=H * scale)
        self.label = tk.Label(parent, image=self.img, bd=0, bg="#111")
        self.label.pack(padx=12, pady=(12, 6))
        self.info = tk.Label(parent, font=("Consolas", 10 if scale >= SCALE else 8), fg="#cfe8c8", bg="#111",
                             justify="left", anchor="w", wraplength=W * scale)
        self.info.pack(fill="x", padx=12, pady=(0, 10))
        self.scr = Screen()
        self.fields = {}
        self.frames = 0
        self.times = []
        self.speed = SpeedEstimator()
        self.time_scale = 1.0  # replay speed: 2 = log plays twice as fast, so divide speed by 2
        self.last_frame = 0.0
        self.status = "waiting for frames..."
        self.prev_px = None
        self.draw()

    def on_frame(self, line):
        parsed = self.parse_frame(line)
        if not parsed:
            return
        self.fields = dict(parsed)
        self.frames += 1
        t = time.time()
        self.last_frame = t
        self.speed.update(to_int(self.fields.get("b"), None), t)
        self.times = [x for x in self.times if t - x < 3] + [t]

    def draw(self):
        stale = time.time() - self.last_frame > NO_DATA_S
        render(self.scr, self.fields, stale)
        self.blit()
        f = self.fields
        d = to_int(f.get("d"), None)
        batt = f"{d / 10:.1f} V" if d is not None else "-"
        rate = len([x for x in self.times if time.time() - x < 3]) / 3
        mps = self.speed.mps(time.time())
        if mps is None:
            spd = "speed -"
        else:
            mps /= self.time_scale  # speed from the distance counter b (1 m steps), rough
            spd = f"speed ~{mps:.1f} m/s"
        self.info.config(text=(
            f"heading {to_int(f.get('e')):03d}   pitch {to_int(f.get('f')):+d}   "
            f"roll {to_int(f.get('g')):+d}   lower arm {f.get('h', '-')}   "
            f"elbow {f.get('i', '-')}   batt {batt}\n"
            f"T {f.get('b', '-')}   TM {f.get('c', '-')}   {spd}   arm motors u {f.get('u', '-')} "
            f"v {f.get('v', '-')}   frames {self.frames}  {rate:.1f}/s   {self.status}"))

    def blit(self):
        """Copy the frame buffer into the image: each LCD pixel is a 5x5 dot with a 1 px gap."""
        px = [tuple(r) for r in self.scr.px]
        if px == self.prev_px:
            return
        self.prev_px = px
        scale = self.scale
        on_dot = " ".join([ON] * (scale - 1) + [GRID])
        off_dot = " ".join([OFF] * (scale - 1) + [GRID])
        gap_row = "{" + " ".join([GRID] * (W * scale)) + "}"
        rows = []
        for r in px:
            row = "{" + " ".join(on_dot if b else off_dot for b in r) + "}"
            rows.extend([row] * (scale - 1))
            rows.append(gap_row)
        self.img.put(" ".join(rows))


def run(port=None, baud=38400, replay=None, speed=1.0):
    q: queue.Queue = queue.Queue()
    stop = threading.Event()
    if replay:
        title = f"OCU LCD - replay {Path(replay).name}"
        th = threading.Thread(target=replay_source, args=(replay, speed, q, stop), daemon=True)
        log_path = None
    else:
        log_dir = LOG_DIR
        log_dir.mkdir(exist_ok=True)
        log_path = log_dir / f"sniff_{datetime.now():%Y%m%d_%H%M%S}_lcd.log"
        title = f"OCU LCD - {port} {baud}"
        th = threading.Thread(target=serial_source, args=(port, baud, q, stop, log_path), daemon=True)

    root = tk.Tk()
    win = LcdWindow(root, title)
    if replay:
        win.time_scale = speed
    if log_path:
        win.status = f"log {log_path.name}"
        print(f"Logging to {log_path}")
    print("Close the window (or Ctrl+C here) to stop.")

    def poll():
        got = False
        while True:
            try:
                kind, val = q.get_nowait()
            except queue.Empty:
                break
            if kind == "frame":
                win.on_frame(val)
                got = True
            else:
                win.status = val
                print(val)
        win.draw()
        root.after(100 if got else 200, poll)

    def close(*_):
        stop.set()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    root.bind("<Escape>", close)
    th.start()
    root.after(100, poll)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        close()
    stop.set()
