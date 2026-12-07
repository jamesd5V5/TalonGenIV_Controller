"""TALON Gen IV laptop controller. Every command runs through here.

Robot control (through the ESP32 in each OCU):
    lcd --drive   the hub: one robot, keys, routines, layered recording       hub.py
                  (no port: the robot paired over Bluetooth, or pick one)
    fleet         every robot paired over Bluetooth (or in a file), one screen fleet_hub.py

Lab tools (how the protocol was found, and how each control was proven):
    scan          find the baud rate of an unknown serial port                tools/scan.py
    sniff         live, labelled byte log of any port                         tools/sniff.py
    fields        live table of the telemetry fields                          telemetry/fields.py
    lcd           redraw the OCU's LCD from telemetry, live or from a log     telemetry/lcd_view.py
    decode        field-by-field decode of saved logs                         telemetry/decode.py
    send          one scripted move in radio packets, to prove a control      tools/send.py

python cli.py lcd --drive
python cli.py fleet
python cli.py fleet fleet_sim.json
python cli.py scan COM5 --listen 4
python cli.py sniff COM5 --baud 38400 --gap 60
python cli.py fields COM5
python cli.py lcd --replay logs/sniff_20261123_141634_fields.log
python cli.py decode logs/sniff_20261123_141634_fields.log --changes --merge 0
python cli.py send COM6 --baud 115200 --move J-60 --after 5 --hold 1
"""

import argparse
import sys


def cmd_scan(args: argparse.Namespace) -> None:
    from tools import scan
    scan.run(args)


def cmd_sniff(args: argparse.Namespace) -> None:
    from tools import sniff
    sniff.run(args)


def cmd_fields(args: argparse.Namespace) -> None:
    from telemetry import fields
    fields.run(args)


def cmd_lcd(args: argparse.Namespace) -> None:
    if args.drive:
        from hub import choose_robot, run_hub
        if args.replay:
            sys.exit("--drive needs a live port, not --replay")
        if not args.port:
            from link.port import find_robots
            args.port = choose_robot(find_robots())
        run_hub(args)
        return
    if bool(args.port) == bool(args.replay):
        sys.exit("Give one of: a port (python cli.py lcd COM5) or --replay logs/<file>.log")
    from telemetry import lcd_view
    lcd_view.run(port=args.port, baud=args.baud, replay=args.replay, speed=args.speed)


def cmd_fleet(args: argparse.Namespace) -> None:
    from fleet_hub import run_fleet
    run_fleet(args)


def cmd_decode(args: argparse.Namespace) -> None:
    from telemetry import decode
    decode.main(args.decode_args)


def cmd_send(args: argparse.Namespace) -> None:
    if not args.port and not args.dry_run:
        sys.exit("Give a port (python cli.py send COM5) or --dry-run")
    from tools import send
    send.run(args)


def main() -> None:
    parser = argparse.ArgumentParser(description="TALON Gen IV / MTRS laptop controller")
    sub = parser.add_subparsers(dest="command", required=True)

    scan = sub.add_parser("scan", help="Find the baud rate of an unknown serial port")
    scan.add_argument("port", nargs="?", help="Serial port, e.g. COM3 (omit to list ports)")
    scan.add_argument("--listen", type=float, default=2.0, help="Seconds to listen per baud rate")
    scan.add_argument("--probe", action="store_true", help="Send a carriage return at each rate")
    scan.set_defaults(func=cmd_scan)

    sniff = sub.add_parser("sniff", help="Live, labelled byte log for mapping controls")
    sniff.add_argument("port", help="Serial port, e.g. COM5")
    sniff.add_argument("port2", nargs="?", help="Optional second port (other direction of a tap)")
    sniff.add_argument("--baud", type=int, required=True, help="Baud rate found by scan")
    sniff.add_argument("--gap", type=float, default=20.0,
                       help="Silence in ms that ends a message (default 20)")
    sniff.add_argument("--name", help="Session name, added to the log file name, e.g. \"arm mapping\"")
    sniff.add_argument("--all", action="store_true",
                       help="Print full bytes for repeats too (log always has everything)")
    sniff.set_defaults(func=cmd_sniff)

    fields = sub.add_parser("fields", help="Live table of Telemetry fields, updated in place")
    fields.add_argument("port", help="Serial port, e.g. COM5")
    fields.add_argument("--baud", type=int, default=38400, help="Baud rate (default 38400)")
    fields.add_argument("--name", help="Session name, added to the log file name")
    fields.set_defaults(func=cmd_fields)

    lcd = sub.add_parser("lcd", help="Window that redraws the OCU LCD from Telemetry, live")
    lcd.add_argument("port", nargs="?", help="Serial port, e.g. COM5 (not needed with --replay)")
    lcd.add_argument("--baud", type=int, default=38400, help="Baud rate (default 38400)")
    lcd.add_argument("--replay", help="Play back a sniff/fields log instead of the port")
    lcd.add_argument("--speed", type=float, default=1.0, help="Replay speed (default 1 = real time)")
    lcd.add_argument("--drive", action="store_true",
                     help="The hub: drive the robot from this window. No port: find the paired robot "
                          "(over USB give the port and --baud 115200)")
    lcd.add_argument("--yes", action="store_true", help="With --drive: skip the safety prompt")
    lcd.set_defaults(func=cmd_lcd)

    from link.port import ESP32_BAUD
    fleet = sub.add_parser("fleet", help="Several robots on one screen: run routines on all, or some")
    fleet.add_argument("file", nargs="?", help="Robot name -> port, e.g. fleet.json "
                                               "(default: every robot paired over Bluetooth)")
    fleet.add_argument("--baud", type=int, default=ESP32_BAUD, help=f"ESP32 baud rate (default {ESP32_BAUD})")
    fleet.add_argument("--yes", action="store_true", help="Skip the safety prompt")
    fleet.set_defaults(func=cmd_fleet)

    decode = sub.add_parser("decode", add_help=False,
                            help="Decode saved logs field by field (cli.py decode -h for options)")
    decode.add_argument("decode_args", nargs="*")
    decode.set_defaults(func=cmd_decode)

    from tools.send import parse_move
    send = sub.add_parser("send", help="Prove a control: rest packets with one --move or --press")
    send.add_argument("port", nargs="?", help="Serial port, e.g. COM5 (not needed with --dry-run)")
    send.add_argument("--baud", type=int, default=38400,
                      help="38400 for the USB-RS232 cable, 115200 for the ESP32 over USB")
    send.add_argument("--seconds", type=float, default=10.0, help="How long to send (default 10)")
    send.add_argument("--move", type=parse_move,
                      help="One move: X, Y, J, K, B, PAN or TILT with an offset from 127, max +/-64, e.g. J-60")
    send.add_argument("--press", choices=["open", "close", "lights"],
                      help="One button held for --hold seconds: gripper open/close, or lights")
    send.add_argument("--after", type=float, default=5.0, help="Seconds of rest frames before the move (default 5)")
    send.add_argument("--hold", type=float, default=1.0, help="Seconds to hold the move, max 2 (default 1)")
    send.add_argument("--name", help="Session name, added to the log file name")
    send.add_argument("--dry-run", action="store_true", help="Print the frames, open no port")
    send.add_argument("--yes", action="store_true", help="Skip the safety prompt")
    send.add_argument("--wait-link", type=float, default=0, metavar="SECONDS",
                      help="Send only FIRE until robot telemetry appears (up to SECONDS), "
                           "then start, like the OCU after power-on. Start it before switching the OCU on")
    send.set_defaults(func=cmd_send)


    # decode has its own options (--changes, -h, ...): pass anything unknown through to it
    args, extra = parser.parse_known_args()
    if args.command == "decode":
        args.decode_args = args.decode_args + extra
    elif extra:
        parser.error(f"unrecognized arguments: {' '.join(extra)}")
    args.func(args)


if __name__ == "__main__":
    main()
