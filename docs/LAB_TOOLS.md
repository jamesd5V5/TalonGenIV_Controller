# Lab tools

How the protocol was found, and how each control was proven before the robot code may send it. All of them
run through `cli.py`, need only pyserial, and log everything to `logs/` (gitignored). Wiring for the OCU's
Telemetry DB9: [TELEMETRY_MAP.md](TELEMETRY_MAP.md). Only one tool can have a port open at a time.

## scan: find the baud rate

The first step with an unknown port. The scanner opens the port at each common baud rate, listens, and
ranks the rates by how readable the incoming data looks.

```
python cli.py scan COM3
```

Run `python cli.py scan` with no port to list the available COM ports.

Options:

- `--listen 2.0` sets how many seconds to listen at each baud rate (default 2).
- `--probe` sends a single carriage return at each rate to prompt a reply. The default is
  listen-only, so the scanner sends nothing to the robot unless you add this flag.

How to read the results: the correct baud rate usually shows the highest "printable %" and
readable text in the preview. Wrong rates show garbage or framing noise. If every rate shows
0 bytes, the robot isn't sending unprompted, so try `--probe`, then check the wiring, or try a null-modem adapter (swaps TX/RX).

## sniff: live byte log

Once `scan` has found the baud rate, `sniff` shows the traffic live with timestamps:

```
python cli.py sniff COM5 --baud 38400 --gap 60
```

```
21:27:50.994    COM5    A  AA 01 80 80 00 00 2C   |......,|
21:27:51.010    COM5  = A   (2x, again)
21:27:51.374 --- drive forward ---
21:27:51.390    COM5    B  AA 01 FF 80 00 00 AB   |.......|
                                 ^^          ^^
21:27:51.420    COM5  = B   (2x, again)
21:27:52.100    COM5  = A   (3x, back)
```

- **Letters for messages:** each distinct message gets a letter (A, B, C, ... then AA, AB) the
  first time it is seen, and its bytes are printed in full. An identical message later prints as
  one short line: `= A (3x, again)` if it came right after itself, `= A (3x, back)` if other
  messages came in between. `Nx` is the total number of times that message has been seen.
- **`^^` markers** on a new message show which bytes differ from the previous new message.
  Those are the bytes belonging to the control you just moved.
- The summary at the end lists how many distinct messages there were and which ones repeated.
- **Labels:** type text and press Enter, such as `drive forward`, to mark the log. Type `q` or
  press Ctrl+C to stop.
- **Full log:** every message, repeats included, is saved to `logs/sniff_<date>_<time>.log`.
- **Two ports:** `python cli.py sniff COM5 COM6 --baud 38400` listens to both directions of a
  tap at once.
- `--all` prints full bytes for repeats too, instead of the short `= A` line.
- `--name "arm mapping"` adds a session name to the log file name (`logs/sniff_<date>_<time>_arm-mapping.log`) and to the top of the log. Every run already gets its own log file.
- `--gap 20` sets how long the line must be quiet, in ms, before a message is treated as complete.
  If messages look split in half or glued together, adjust it.

### Mapping routine

For each control: type a label, move it **slowly** from rest to full and back, then let it rest.
Move one axis and flip one switch at a time. Keep the fire-control key on **SAFE**.

Speed-knob test: (1) leave the joysticks at rest and turn a speed knob. If bytes change, the knob is
sent separately. (2) Hold the drive stick fully forward and turn the DRIVE knob. If the drive byte
shrinks, the controller is scaling the joystick value before sending it.

## fields: live telemetry table

```
python cli.py fields COM5                    # 38400 by default
python cli.py fields COM5 --name "lower arm"
```

Wiring: OCU Telemetry pin 3 → adapter pin 2, pin 5 → pin 5. Shows one row per field of the
`$2001a0b00000...W256` frame, updated in place: current value, first value, min, max, number of
changes, and how long ago it last changed. A field turns **black on yellow** for 1.5 s when it
changes, then stays yellow so you can see which fields have moved.

- `m` or space: drop a numbered mark in the log (press it right before moving a control).
- `r`: reset first/min/max/changes, e.g. before mapping the next control.
- `q` or Ctrl+C: quit. Prints which fields changed, with min and max.

Every frame is logged to `logs/sniff_<date>_<time>_fields.log` in the sniff format, so
`python cli.py decode --merge 0` reads it (marks show up as labels).

## lcd: the OCU screen on the laptop

```
python cli.py lcd COM5                                              # live
python cli.py lcd --replay logs/sniff_20261123_141634_fields.log --speed 2   # play back a log
```

Opens a window that redraws the OCU LCD from the Telemetry fields: `T`/`TM` distance, B/V bars
(V from `d`, B is not in the telemetry), robot from above with the north needle and heading (`e`),
front view leaning with roll (`g`), and side view with the arm (`h`, `i`) leaning with pitch (`f`).
Shows "NO INFO. BACK" after 2 s with no frames. Live runs also log to `logs/sniff_<date>_<time>_lcd.log`.
Checked against the real LCD on 2026-11-23. The readout under the screen adds a rough speed worked
out from the distance counter. Close the window or press Esc to stop. Only one program can have
COM5 open, so run `lcd` or `fields`, not both.

## decode: saved logs, field by field

Splits each frame in a log into fields and summarises which fields changed, and under which
labels or marks.

```
python cli.py decode                                  # latest log
python cli.py decode logs/<file>.log --changes        # only the fields that changed, frame by frame
python cli.py decode logs/<file>_fields.log --merge 0 # fields/lcd logs: one line per frame already
python cli.py decode --all --clean                    # every log, skip frames with non-ASCII bytes
python cli.py decode -h                               # all options
```

Repeated tags get a number (`y#2`). Fields are read tag first (`W256` = W:256).

## send: prove a control

Sends the robot rest packets in the radio-line format (link/packet.py), like an OCU start-up, with
**one** short move or button press. This is how a control gets proven before the hub will send it.
Ctrl+C sends 10 rest frames before closing. Everything goes to `logs/send_<date>_<time>.log`.

```
python cli.py send --dry-run --move K-60                         print the frames, send nothing
python cli.py send COM6 --baud 115200 --move J-60 --hold 1       lower arm up for 1 s (5 s in)
python cli.py send COM6 --baud 115200 --move Y+30 --hold 1       drive forward, slow
python cli.py send COM6 --baud 115200 --press open --hold 1      gripper open
```

`--move` takes `X` (turn), `Y` (drive), `J` (lower arm), `K` (upper arm), `B` (wrist), `PAN`, `TILT`
with an offset from 127 (max ±64). `--press` takes `open`, `close`, `lights`. `--hold` is capped at 2 s.
Once a control moves the robot, add its name to `PROVEN_AXES` in `link/frame.py`, and its keys light up in the hub.
