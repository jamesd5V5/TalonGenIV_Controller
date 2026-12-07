"""Prove a control on the radio line: rest packets, with one short move or button press (python cli.py send).

Default is REST ONLY: every control at rest, nothing moves. Add one of:

    --move FIELD+N / FIELD-N   one proportional control, offset N (1..64) from 127, for --hold seconds
        X  turn       (- left,  + right)        J  lower arm (- up, + down)
        Y  drive      (- back,  + forward)      K  upper arm (- up, + down)
        B  wrist      (- CCW,   + CW)
        PAN  camera pan (- left, + right)       TILT  camera tilt (- down, + up)
    --press open | close | lights              one E-bit button, held for --hold seconds

starting --after seconds in. Values are what the OCU's DB9 copy sends for that control
(docs/COMMAND_MAP.md); this tool is how we find out whether the radio line takes them too.

Frames are wrapped in the blue board's packet format (link/packet.py), three packets per cycle,
like an OCU start-up: counter from 0000, FIRE every 3 s, wglod/woout texts for ~17 s.
The port opens with DTR/RTS low, so an ESP32 on USB (esp32/ocu_passthrough, 115200) is not reset.
Anything the port sends back is printed and logged.
"""

import argparse
import re
import sys
import threading
import time
from datetime import datetime

from link import packet
from link.frame import END_REST_FRAMES, MAX_AXIS_OFFSET, PERIOD_S, RADIO_E_PATTERN, Command, build_radio_frame
from telemetry.common import LOG_DIR, hexs
from functions.health import TELEM_RE

MAX_HOLD_S = 2.0
MOVE_FIELDS = {"X": "x", "Y": "y", "J": "j", "K": "k", "B": "b", "PAN": "a", "TILT": "a"}
PRESSES = {"open": Command(grip=1), "close": Command(grip=-1), "lights": Command(lights=True)}


def parse_move(text: str) -> Command:
    m = re.fullmatch(r"(X|Y|J|K|B|PAN|TILT)([+-]\d{1,3})", text.strip().upper())
    if not m:
        raise argparse.ArgumentTypeError("use X, Y, J, K, B, PAN or TILT with a signed offset, e.g. K-60 or PAN+40")
    name, offset = m.group(1), int(m.group(2))
    if not 0 < abs(offset) <= MAX_AXIS_OFFSET:
        raise argparse.ArgumentTypeError(f"offset must be 1..{MAX_AXIS_OFFSET} either way (127 +/- {MAX_AXIS_OFFSET})")
    fields = {MOVE_FIELDS[name]: 127 + offset}
    if name in ("PAN", "TILT"):
        fields["pan"] = name == "PAN"
    return Command(**fields)


def strip_e(frame: str) -> str:
    """Frame without E's every-3rd-frame heartbeat bit (4096), so the screen only prints real changes."""
    return re.sub(r"E(\d{5})", lambda m: f"E{int(m.group(1)) & ~4096:05d}", frame)


def reader(ser, log, stop: threading.Event, t0: float, linked: threading.Event = None):
    """Print what comes back, one line per message: split on LF, or after 50 ms of quiet."""
    buf, last_rx = b"", 0.0

    def emit(chunk: bytes):
        t = time.perf_counter() - t0
        text = "".join("\\r" if b == 13 else "\\n" if b == 10 else chr(b) if 32 <= b < 127 else "."
                       for b in chunk)
        printable = all(32 <= b < 127 or b in (13, 10) for b in chunk)
        line = f"{t:7.3f}  RX  |{text}|" if printable else f"{t:7.3f}  RX  {hexs(chunk)}  |{text}|"
        m = TELEM_RE.search(chunk)
        if m and linked is not None:
            linked.set()
        if m:   # robot telemetry: show only the fields that say whether it is taking commands
            d, e, h, i = (m[name].decode() for name in "dehi")
            state = "ACTIVE" if d != "000" else "not taking commands (battery/arms read 0)"
            print(f"{t:7.3f}  RX  telemetry  battery d={d}  heading e={e}  arms h={h} i={i}  -> {state}")
        else:
            print(line)
        log.write(line + "\n")
        log.flush()

    while not stop.is_set():
        try:
            data = ser.read(ser.in_waiting or 1)
        except Exception:
            return
        now = time.perf_counter()
        if data:
            buf += data
            last_rx = now
            while b"\n" in buf:
                idx = buf.index(b"\n") + 1
                emit(buf[:idx])
                buf = buf[idx:]
        elif buf and now - last_rx > 0.05:
            emit(buf)
            buf = b""
    if buf:
        emit(buf)


def run(args: argparse.Namespace) -> None:
    if args.move and args.press:
        sys.exit("one at a time: --move or --press")
    move = args.move or (PRESSES[args.press] if args.press else None)
    if args.hold > MAX_HOLD_S:
        sys.exit(f"--hold is capped at {MAX_HOLD_S} s")
    if move and args.after + args.hold > args.seconds:
        sys.exit("--after + --hold must fit inside --seconds")

    e_pattern = RADIO_E_PATTERN

    def make(cmd: Command = Command(), e: int = RADIO_E_PATTERN[1]) -> bytes:
        return build_radio_frame(cmd, e=e)

    def frame_at(i: int, t: float) -> bytes:
        e = e_pattern[i % 3]
        if move and args.after <= t < args.after + args.hold:
            return make(move, e=e)
        return make(e=e)

    counter = [0]   # the OCU starts at 0000 when it links
    extras = packet.BootExtras()

    def wire(frame: bytes) -> bytes:
        """The three radio packets for one frame."""
        data, counter[0] = packet.build_cycle(counter[0], frame)
        return data

    print("Plan:")
    print(f"  {args.seconds:.1f} s of frames every {PERIOD_S*1000:.0f} ms on {args.port or '(dry run)'} at {args.baud}")
    if move:
        what = f"--press {args.press}" if args.press else "--move"
        print(f"  {what}: {make(move).decode().strip()} from {args.after:.1f} s "
              f"to {args.after + args.hold:.1f} s, rest frames otherwise")
    else:
        print("  REST FRAMES ONLY (nothing should move)")
    print(f"  Rest frame: {make(e=e_pattern[1]).decode().strip()}")
    print(f"  One rest cycle on the wire: {packet.build_cycle(0, make(e=e_pattern[1]))[0].hex(' ')}")
    print("  Copies an OCU start-up: counter from 0000, FIRE every 3 s, wglod/woout messages for ~17 s")
    print("  Ctrl+C at any time sends rest frames and stops.\n")

    if args.dry_run:
        t = 0.0
        i = 0
        last = None
        while t < args.seconds:
            f = frame_at(i, t)
            tag = f.decode().strip()
            if strip_e(tag) != last:
                print(f"{t:7.3f}  TX  {tag}")
                last = strip_e(tag)
            i += 1
            t = i * PERIOD_S
        print(f"\nDry run: {i} frames, nothing sent.")
        return

    import serial
    LOG_DIR.mkdir(exist_ok=True)
    name = f"_{args.name.strip().replace(' ', '-')}" if args.name else ""
    log_path = LOG_DIR / f"send_{datetime.now():%Y%m%d_%H%M%S}{name}.log"
    log = open(log_path, "w", encoding="utf-8")
    log.write(f"# send {args.port} {args.baud} 8N1, started {datetime.now():%Y-%m-%d %H:%M:%S}\n")
    log.write(f"# move: {move}, after {args.after}, hold {args.hold}, seconds {args.seconds}\n")

    if not args.yes:
        input("Robot on blocks, arm clear, someone at the power switch? Enter to start, Ctrl+C to quit. ")

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, args.baud, 0.05
    ser.dtr = False   # DTR/RTS low on open: no auto-reset of an ESP32 on USB
    ser.rts = False
    ser.open()
    stop = threading.Event()
    linked = threading.Event()
    t0 = time.perf_counter()
    rx = threading.Thread(target=reader, args=(ser, log, stop, t0, linked), daemon=True)
    rx.start()

    if args.wait_link:
        # Like the OCU after power-on: only FIRE every 3 s until the robot's telemetry shows up,
        # then the start-up and the packet cycles (counter from 0000).
        print(f"Waiting for robot telemetry (up to {args.wait_link:.0f} s), sending FIRE every 3 s. "
              "Switch the OCU on now.")
        log.write("# waiting for telemetry, FIRE only\n")
        try:
            while not linked.is_set():
                if time.perf_counter() - t0 > args.wait_link:
                    print("No telemetry seen. Nothing but FIRE was sent. Stopping.")
                    stop.set(); rx.join(timeout=0.5); ser.close(); log.close()
                    return
                ser.write(packet.FIRE)
                linked.wait(packet.FIRE_PERIOD_S)
        except KeyboardInterrupt:
            print("Stopped while waiting. Nothing but FIRE was sent.")
            stop.set(); rx.join(timeout=0.5); ser.close(); log.close()
            return
        msg = f"Telemetry seen at {time.perf_counter() - t0:.1f} s: starting the OCU start-up now (times below restart at 0)"
        print(msg)
        log.write(f"# {msg}\n")
        time.sleep(1.0)
        t0 = time.perf_counter()

    i = 0
    last = None
    try:
        while True:
            target = t0 + i * PERIOD_S
            now = time.perf_counter()
            if target > now:
                time.sleep(target - now)
            t = time.perf_counter() - t0
            if t >= args.seconds:
                break
            f = frame_at(i, t)
            ser.write(extras.due(t) + wire(f))
            tag = f.decode().strip()
            log.write(f"{t:7.3f}  TX  {tag}\n")
            if strip_e(tag) != last:
                print(f"{t:7.3f}  TX  {tag}")
                last = strip_e(tag)
            i += 1
    except KeyboardInterrupt:
        print("\nStopped: sending rest frames.")
    finally:
        try:
            for n in range(END_REST_FRAMES):
                ser.write(wire(make(e=e_pattern[(i + n) % 3])))
                time.sleep(PERIOD_S)
        except KeyboardInterrupt:
            print("Second Ctrl+C: rest frames cut short.")
        stop.set()
        rx.join(timeout=0.5)
        ser.close()
        log.write(f"# done, {i} frames + {END_REST_FRAMES} rest frames\n")
        log.close()
        print(f"Sent {i} frames + {END_REST_FRAMES} rest frames. Log: {log_path}")
