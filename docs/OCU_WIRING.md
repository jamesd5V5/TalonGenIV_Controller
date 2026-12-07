# Inside the OCU: wiring, the ESP32, and the radio protocol

The OCU (Operator Control Unit) is the robot's stock controller. This page covers how its commands reach
the radio, where the ESP32 sits, and the packet format on that line. Everything here was found with the
OCU opened, a multimeter, a scope and a USB-RS232 cable. There was no schematic.

## Signal path (RF mode)

```
PC/104 computer ─► blue board (serial router) ─► comms switch ─► FreeWave radio ─► Data antenna ))) robot
                         │        ▲                  (RF = down)
                         │        └── telemetry (radio's white wire, out of the radio)
                         └─► commands (brown) ──► ESP32 ──► radio's brown wire (FreeWave pin 7, into the radio)
                                                    ▲
                                          laptop (USB or Bluetooth)
```

Both radio lines are **RS-232 (idle -5.5 V)**, 38400 8N1. Brown carries commands into the radio; white
carries telemetry out of it. The OCU also puts buffered copies of both on its Telemetry DB9 (pins 2 and 3),
but those are outputs only: the DB9s cannot send commands, which is why the ESP32 sits inside the OCU.

## The ESP32 (`esp32/ocu_passthrough`)

One ESP32 per OCU, in line between the blue board and the radio. Board: original ESP32 (WROOM-32E), for
Classic Bluetooth, so the laptop sees it as a normal COM port (`OCU-<ROBOT_ID>`).

| ESP32 pin | Connects to |
|---|---|
| TX2 (GPIO17) | 330 Ω → the radio's brown wire (FreeWave pin 7, radio input) |
| RX2 (GPIO16) | network ← top-row white lug (telemetry out of the radio) |
| D4 (GPIO4) | network ← the lug the radio's brown used to be on (the blue board's commands) |
| GND | ground lug on the comms switch |

Each network turns ±5.5 V into a safe input: `lug --47k--+-- pin`, with `pin --22k-- 3V3` and `pin --47k-- GND`
(-5.5 V idle → ~0.4 V, +5.5 V → ~3.0 V). All radio-side UARTs run inverted in software. The radio accepts the
ESP32's inverted 0 / 3.3 V output through 330 Ω, so no MAX3232 is needed.

What it does:

| Situation | What the radio gets |
|---|---|
| Laptop silent (for 500 ms) | The OCU's own bytes, unchanged: the OCU drives as stock |
| Laptop sending | The laptop's bytes |
| Laptop sending, operator touches an OCU control | The OCU, at once (`# OCU OVERRIDE`), until its controls rest for 1.5 s (`# OCU RELEASED`) |
| OCU just powered up, drive stick not yet centred | The OCU's bytes with the turn (X) held at 127: **boot drive lock** |

- Switching only happens between whole OCU bursts. A laptop packet cut by an override fails its CRC and the
  robot ignores it.
- **Boot drive lock:** after power-up the OCU's drive puck reads off centre until the stick is moved
  (it sent X082 / X039 untouched, and the robot spun by itself). Until the stick reads centred once, the
  ESP32 rewrites X to 127 in both the text frame and the binary copy, then fixes the escapes, length and CRC.
  The rewrite is `link/drive_lock.py` in Python, tested on every X value and 5,360 captured packets. The
  ESP32 checks its C++ copy against vectors generated from it (`tools/gen_drive_lock_vectors.py`) at every
  boot, and passes the OCU through untouched if the self-test fails.
- Status lines (`# ...`) go to the laptop on USB and Bluetooth; `link/robot.py` reads them.
- Bluetooth is limited to an allow-list of laptop addresses (`secrets.h`, from `secrets.example.h`).
- Flash: Arduino IDE or `arduino-cli compile --fqbn esp32:esp32:esp32 esp32/ocu_passthrough`, then
  `upload -p COM6`. Set `ROBOT_ID` first.

## Radio line protocol

Captured on the comms switch lugs with the USB-RS232 cable, RX only. Code: `link/packet.py`.

### Command packets (every ~108 ms, three in a row)

```
2A  LEN  0B 01  <type, 4 bytes>  02 02 01 20  01 01  <payload length, 2 bytes LE>  <counter, 2 bytes BE>  <payload>  <CRC, 2 bytes BE>
```

- `LEN` = every byte on the wire, from `2A` to the end of the CRC.
- Counter: +1 per packet, shared by all three types. Starts at `0000` when the OCU links.
- A `2A` byte inside the packet is sent as `5C 2A`.
- CRC = **CRC-16/XMODEM** (poly 0x1021, init 0) over the wire bytes from `LEN` to the end of the payload.
  Found by trying common CRC-16 variants against captured packets until one matched every packet.
- `link/packet.py` rebuilds every captured cycle byte for byte (the tests check two of them).

| Type | Payload at rest | Carries |
|---|---|---|
| `05 04 01 21` | `21 00 80 FF 80 FF` | Drive X and Y again, as value + check byte pairs |
| `01 06 01 31` | `02 80 FF 80 FF` | Arm J and K again, same pairs |
| `94 04 01 07` | `U001X127Y127J127K127A127B127C08D01E00004F0L127\r\n` | The command frame ([COMMAND_MAP.md](COMMAND_MAP.md)) |

The binary copies must agree with the text frame. When they didn't (the laptop sent "rest" in the arm packet
and "move" in the frame), the arm only twitched.

### Other messages on the command line

| Message | When | Bytes |
|---|---|---|
| `FIRE` | Every 3 s from power-on, also mid-stream | Always `46 49 52 45 04 C5 09 00 01 02 FF 03 01 02 50 03 07 01 00 00 00 00 00 63 00 79 A3` |
| Text messages | About once a second for ~17 s after the link comes up | No `2A` envelope: `0B 01 89 04 01 0A 0A 0A 01 0A 02 01 <len LE> 00 00 02 <text> <byte sum of text> 03` |

The meaning of `FIRE`, `wglod` and `woout` is unknown. The laptop copies them exactly (`packet.BootExtras`).

### OCU start-up sequence

1. Power on: `FIRE` every 3 s, nothing else, for about 35 s.
2. Text `0001wglod;1;`.
3. Packet cycles start, counter `0000`.
4. Text messages about once a second: `wglod;1`, `woout;1`, `wglod;2`, `woout;1` ... `wglod;8`, `woout;1`, `wglod;1`.
5. Normal running: packet cycles plus `FIRE`.

The robot only takes commands after this start-up. Without it, telemetry reports `d000` (battery) and
`h000 i0000` (arms) while heading and pitch still come through: "linked, not taking commands".

### Why the OCU sometimes has to be rebooted to link

A capture of a failed boot shows the blue board sending its commands in a different format:

| | Failed boot | Good boot |
|---|---|---|
| `FIRE`, text messages | Sent normally | Sent normally |
| Packet envelope (`2A`, `LEN`, CRC) | **Missing**: bare `0B 01 ...` packets | Present |
| Counter | Always `0000` | Counts up from `0000` |
| Command frame | Longer: `U001V000X029Y127J...F0G0H0L127M0T0W0Z0S0` | `U001X029Y127J...F0L127` |
| Robot | Never links | Links |

The robot ignores the unwrapped packets, so a power cycle is needed. What makes the OCU pick the wrong format
is not known; it may be the order in which its boards finish booting.

## Boards inside the OCU

| Board | Identification | Role |
|---|---|---|
| FreeWave radio | LLR0020SP, 2.4 GHz modem board, MCU MC9S12XA256 | Data radio to the robot (2.4 GHz FHSS), white 10-pin header |
| Blue board | DSI-520-0101-C, firmware V1.0.01 | Serial router: one RX/TX LED pair per channel (DEBUG, FIBER, SBC, MISC, ...) |
| Foster-Miller "Interface System Rev 3.0" | Two PT78ST1xx regulators | Drives the Telemetry and Download & Key DB9s |
| PC/104 computer | CPU board with RAM | Builds the command frames |
| Optelecom-NKF 9245DR | 850 / 1310 nm | Fiber-optic video receiver with a data channel, used in fiber mode |

## FreeWave 10-pin header

| Pin | Wire | Function |
|---|---|---|
| 1 | Yellow | B+ power in (+15 V measured, OCU on) |
| 2 | Green | Setup / interrupt, wired straight to Telemetry DB9 pin 1. **Grounding it puts the radio in Setup mode and drops the link** |
| 4, 6 | Grey | Ground |
| 5 | White | Data out of the radio (telemetry), RS-232 |
| 7 | Brown | Data into the radio (commands), RS-232 |
| 3, 8–10 | none | |

## Comms mode switch

MS24525 military toggle, ON-OFF-ON, 12 lugs. **Up = Fiber Optic, centre = Wire Tether (will not link),
down = RF** (normal). Change it only with both units off.

| Row | Col 1 | Col 2 | Col 3 | Col 4 |
|---|---|---|---|---|
| Top (connected in RF) | White → blue board | Brown → blue board | Ground | Ground |
| Middle (commons) | White → FreeWave pin 5 | Brown → FreeWave pin 7 | Blue (unknown) | Ground |

## Panel DB9s

Levels are set by the OCU alone (the same with the robot on, off or linked).

| Telemetry pin | Level | Meaning |
|---|---|---|
| 1 | +3.5 V | **FreeWave setup pin, direct.** Never ground it |
| 2 | -5.3 V | Copy of the OCU's commands (RS-232, output only) |
| 3 | -7 V | Copy of the robot telemetry (RS-232, output only) |
| 5 | ground | |
| 9 | +5 V | |

Download & Key: pin 2 is an OCU output (-5.5 V), pin 3 a steady +5 V, pin 5 ground. It ignored command
frames sent into it at 38400. Early tests read the DB9 pins mirrored, so "ground" was really pin 1, which
is why listening on the port first dropped the link.

## Powering the ESP32 from the OCU

The radio's B+ (yellow, FreeWave pin 1) measures **+15 V** with the OCU on. Plan: 15 V tap → 1 A inline fuse →
buck converter set to 5.0 V (before connecting) → ESP32 VIN / GND. Not from USB and the buck at the same time.

## Safety

- Robot on blocks, tracks off the ground, arm clear, whenever the laptop sends anything.
- Never ground Telemetry pin 1.
- The radio lines are RS-232: never wire them straight to an ESP32 pin. Use the resistor networks above.
- Change the comms switch only with both units off, and return it to RF.
