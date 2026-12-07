"""Find the baud rate of an unknown serial port (python cli.py scan COM5).

Opens the port at every common rate, listens, and ranks the rates by how much of what arrived
is printable text. Listen-only unless --probe, which sends one carriage return per rate.
"""

import argparse
import time

import sys

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is required:  pip install pyserial")

COMMON_BAUDS = [1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400]


def printable_ratio(data: bytes) -> float:
    """Fraction of bytes that are printable ASCII or common whitespace."""
    if not data:
        return 0.0
    good = sum(1 for b in data if 32 <= b <= 126 or b in (9, 10, 13))
    return good / len(data)


def preview(data: bytes, n: int = 40) -> str:
    """Short, safe-to-print preview of received bytes."""
    return "".join(chr(b) if 32 <= b <= 126 else "." for b in data[:n])


def list_com_ports() -> None:
    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found. Is the USB-RS232 adapter plugged in?")
        return
    print("Available ports:")
    for p in ports:
        print(f"  {p.device:8} {p.description}")


def run(args: argparse.Namespace) -> None:
    if not args.port:
        list_com_ports()
        print("\nUsage: python cli.py scan COM3")
        return

    mode = "probe (sends CR)" if args.probe else "listen-only"
    print(f"Scanning {args.port}, 8N1, {args.listen:.1f}s per rate, {mode}\n")
    print(f"{'baud':>7}  {'bytes':>6}  {'printable':>9}  preview")
    print("-" * 70)

    results = []
    for baud in COMMON_BAUDS:
        try:
            with serial.Serial(args.port, baud, bytesize=8, parity="N",
                               stopbits=1, timeout=0.1) as ser:
                ser.reset_input_buffer()
                if args.probe:
                    ser.write(b"\r")
                data = b""
                end = time.time() + args.listen
                while time.time() < end:
                    data += ser.read(256)
        except serial.SerialException as e:
            sys.exit(f"Could not open {args.port}: {e}")

        ratio = printable_ratio(data)
        results.append((baud, len(data), ratio))
        print(f"{baud:>7}  {len(data):>6}  {ratio:>8.0%}  {preview(data)}")

    print("-" * 70)
    heard = [r for r in results if r[1] > 0]
    if not heard:
        print("No data at any rate. Try --probe, check the cable, or try a null-modem adapter.")
        return
    best = max(heard, key=lambda r: (r[2], r[1]))
    print(f"Best guess: {best[0]} baud ({best[2]:.0%} printable, {best[1]} bytes)")
    if best[2] < 0.8:
        print("Low confidence: data may be binary, or the framing (8N1) may be wrong.")
