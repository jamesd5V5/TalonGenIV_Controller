# Telemetry Mapping (OCU Telemetry DB9)

What the OCU's **Telemetry** DB9 port sends, how to wire it, and what each field means.
Mapped 2026-11-23 by moving one thing at a time and watching which field changed
(`cli.py fields`, see [LAB_TOOLS.md](LAB_TOOLS.md)). The same frames reach the laptop through the ESP32,
which listens on the radio's telemetry line.

## Wiring

| OCU Telemetry DB9 | → | USB-RS232 adapter DB9 | Notes |
|---|---|---|---|
| **Pin 3** (OCU transmit) | → | **Pin 2** (RX) | Telemetry data comes out here |
| **Pin 5** (ground) | → | **Pin 5** (ground) | Must be the real pin 5, see below |
| everything else | | not connected | Leave adapter pin 3 (TX) empty |

- **Check the pin numbers on the connector face.** Early tests used mirrored numbering on the
  OCU side (1↔5, 2↔4, 6↔9, 7↔8; 3 stays 3), so "ground" was really pin 1 (+4 V). That broke the
  link, garbled the data and made commands lag. With the real pin 5 as ground, the link and
  driving work normally while you listen.
- **Don't plug a straight-through DB9 cable in.** That puts the adapter's TX on the OCU's pin 3,
  so two outputs fight and the robot link drops, even with the adapter unpowered.
- Adapter: FTDI FT232R, shows up as **COM5**.

### Pin voltages (against real pin 5, OCU on, 2026-11-25; the same with the robot linked or off)

| Port | Pin 1 | Pin 2 | Pin 3 | Pin 4 | Pin 6–8 | Pin 9 |
|---|---|---|---|---|---|---|
| Telemetry | +3.5 V | -5.3 V (OCU command stream out) | -7 V (telemetry out) | 0 V | 0 V | +5 V |
| Download & Key | 0 V | -5.5 V (OCU output) | +5 V | 0 V | 0 V | +5 V |

Telemetry pin 2 carries the OCU's command stream (see [COMMAND_MAP.md](COMMAND_MAP.md)).
No pin changes with the robot or the link: every level comes from the OCU. Download & Key pin 3 is a
steady +5 V (the 0 V readings on 2026-11-24 were most likely bad readings).
Leave pin 1 and pin 9 unconnected on both ports.

## Serial settings and frame format

| Item | Value |
|---|---|
| Baud | **38400**, 8N1 |
| Rate | About **3.3 frames per second**, sent all the time while linked |
| Frame | ASCII, 116–117 bytes, starts with `$2001`, ends with CR LF |
| Field format | **Letter first, then value**: `a0` `b00000` ... `W256` |
| Direction | Robot status coming back (telemetry), **not** the operator's commands |

Example frame:

```
$2001a0b00007c00000d289e132f000g006h052i0119j00022252k00.000000l?m000.000000n?o0q0r020s020t000u0v0Q00000R00000W256
```

The OCU pauses about 30 ms partway through each frame, so `sniff` with the default `--gap 20`
splits frames in two. `fields` and `lcd` split on the line end instead, so they're not affected.

## Field map

| Field | Meaning | Units / range seen | Confidence | How we know |
|---|---|---|---|---|
| `$` | Frame header `2001` | Never changed | – | |
| `a` | ? | Always 0 | Unknown | |
| `b` | **Distance, total** (LCD `T:`) | 2 → 19, counts up while driving | Confirmed | Goes up with `c`; did not reset with the trip switch. Was 6 after a robot power cycle, so it may count from power-on |
| `c` | **Distance, trip** (LCD `TM:`) | Counts up while driving | Confirmed | Dropped 3 → 0 about 1.5 s after RESET TRIP METER |
| `d` | **Robot battery voltage ×10** | 283–290 (≈28.8 V), 308 after a battery change | Confirmed | Sags while turning; went 288 → 308 when the batteries changed, and the OCU V bar went 1/4 → about 1.25/4 |
| `e` | **Heading**, degrees | 112–276 seen | Confirmed | 151 → 213 turning right, back turning left; matches the LCD heading (e.g. `155SE`). Gets thrown off by tilting and by the motors |
| `f` | **Pitch**, degrees | -20 to +26 | Confirmed | +26 front lifted, -19 back lifted; matches LCD "body" |
| `g` | **Roll**, degrees | -26 to +24 | Confirmed | +24 right side up, -26 left side up; matches LCD "tilt" |
| `h` | **Lower arm angle** | 52–109 | Confirmed | Moves only with the lower arm |
| `i` | **Upper arm (elbow) angle** | 15–119 | Confirmed | Moves with the upper arm; also moves opposite to `h` when the lower arm moves (`h + i` stays constant) |
| `j` | **Robot hour meter, minutes** (likely) | 22210 → 22319 | Likely | +1 per minute, only while the robot is on (22319 min ≈ 372 h) |
| `k` | GPS latitude | `00.000000` | Likely | Format matches; no fix yet, so never seen with real values |
| `l` | GPS N/S | `?` | Likely | `?` = no fix |
| `m` | GPS longitude | `000.000000` | Likely | Format matches; no fix yet |
| `n` | GPS E/W | `?` | Likely | `?` = no fix |
| `o` | ? | Always 0 | Unknown | |
| `q` | ? | Always 0 | Unknown | |
| `r` | ? Possibly arm motor temperature | Always 020 | Guess | Did not change with batteries |
| `s` | ? Possibly arm motor temperature | 015 / 020 | Guess | Flickered 015 ↔ 020 early in a session, then stayed 020 |
| `t` | ? Not speed | Always 000 | Unknown | Stayed 000 driving at slow, medium and fast speed settings |
| `u` | **Lower arm motor activity** (probably current) | 0–9, 0 when stopped | Likely | Non-zero only while the lower arm moves |
| `v` | **Upper arm motor activity** (probably current) | 0–20, 0 when stopped | Likely | Non-zero only while the upper arm moves |
| `Q` | ? | Always 00000 | Unknown | |
| `R` | ? | Always 00000 | Unknown | |
| `W` | ? Constant | Always 256 | Unknown | |

**Not in the telemetry:** gripper open/close, wrist, camera pan/tilt (nothing changed when they
moved), the OCU's own battery (LCD **B** bar), the per-battery status lights on the robot, and
the OCU speed dials (drive, arm, pan/tilt). The dials are OCU-side settings; the robot doesn't
report them back.

**Speed** can be worked out from `b`: about 1 m per 5 s at the slow setting and about 1.5 m/s
at the fast setting (2026-11-23). `b` only counts whole metres, so this is rough.

## OCU LCD vs fields (Vehicle Status page)

**Checked side by side:** `python cli.py lcd COM5` drawn from these fields matches the real
OCU LCD for every item below (2026-11-23).

| LCD item | Field | How it's drawn |
|---|---|---|
| `T:14M` (top left) | `b` | `T:<b>M` |
| `TM:4M` (top middle) | `c` | `TM:<c>M` |
| Left: robot from above, N needle, `154SE` | `e` | Robot faces up; N needle at `e` degrees counterclockwise from up; text = `e` + compass letters (8 points) |
| Middle: robot from the front, number | `g` (roll) | Leans with `g`, + = right side up; number = `g` |
| Right: robot from the side, number | `f` (pitch) | Leans with `f`, + = nose up; number = `f` |
| Right: arm on the side view | `h`, `i` | Lower arm at `180 - h` degrees up from forward, upper arm at `180 - h - i` |
| **V** bar | `d` | 4 segments, scaled by the OCU; see below |
| **B** bar | – | Not in telemetry (OCU battery) |
| "NO INFO. BACK" | – | No frames for 2 s |

V bar readings so far (by eye): `d` 288 = 1/4, `d` 308 ≈ 1.25/4. These are the calibration
points in `telemetry/lcd_view.py` (`V_CAL`), so the V bar is the one part that is only approximate: a full-battery
reading would pin it down.
