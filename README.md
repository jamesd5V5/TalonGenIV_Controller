# TALON Gen IV Controller

Laptop control of a TALON Gen IV bomb-disposal robot, through its stock operator control unit (OCU) and the
OCU's own radio. Nothing about the link was documented: the serial settings, the radio packet format, its
CRC and the start-up handshake were all reverse-engineered with a multimeter, a scope and a USB-RS232 cable.
An ESP32 inside the OCU now lets a Python program drive every control, run behaviors on live telemetry,
and hand the radio back to the operator the moment they touch a stick.

<p align="center">
  <img src="docs/media/boot.gif" width="540" alt="Pixel-art LCD: a tracked robot drives across, waves its arm, LINK OK"><br>
</p>

## What it does

- **Drives the robot from a laptop:** tracks, both arm joints, wrist, gripper, camera pan and tilt, from the
  keyboard, through the same radio the OCU uses. The OCU stays stock: no reprogramming of either radio.
- **Runs behaviors on telemetry:** timed dances, closed-loop "arm to angle", "face a heading" on a slow, laggy
  compass, and teach-by-demonstration recordings with layers (record a take, add more on top while it replays).
- **Is safe to share with an operator:** the ESP32 gives the radio back the instant an OCU control moves, and
  the laptop cancels what it was doing. Routines refuse to start or keep running past 15° of tilt. Only
  controls proven on the robot ever reach the radio.
- **Scales to a fleet:** any number of robots on one screen, each with its own controller and safety
  rules. Run "wave" on two robots and "nod" on a third in the same tick. Simulated robots fill in for
  hardware that isn't wired up yet.
- **Redraws the OCU's screen** on the laptop from decoded telemetry (heading, pitch, roll, arm pose, battery).

## How it works

```
                     USB or Bluetooth                                          2.4 GHz
 laptop (Python) ──────────────────────► ESP32 ──► OCU's FreeWave radio ))))))))))))) robot
       ▲                                  ▲  │
       └──── telemetry + "# OCU OVERRIDE" ┘  └── passes the OCU's own commands through
                                                 whenever the laptop is quiet or the operator takes over
```

Every 110 ms the laptop reads the robot's telemetry, decides one command, and writes one packet cycle: three
binary packets with a counter and a CRC-16/XMODEM, exactly as the OCU's own board would.
[docs/OCU_WIRING.md](docs/OCU_WIRING.md) has the wiring and the protocol, and
[docs/HOW_IT_WAS_SOLVED.md](docs/HOW_IT_WAS_SOLVED.md) is the story of how each piece was found.

## Architecture

The robot program follows the layering of SeeByte's Neptune autonomy framework:

| Layer | Here | Job |
|---|---|---|
| Operator interface | `hub.py` (one robot), `fleet_hub.py` (many) | Windows: LCD, telemetry, keys, routines, recording |
| Multi-vehicle tasking | `fleet.py` | Hands a routine to each selected robot; each robot still decides for itself |
| Mission executive | `executive.py` | One behavior in charge at a time; checks what it needs; guards veto; OCU override cancels |
| Behaviors | `behaviors/` | Decide what the robot does. Return a `Command`, never touch a port |
| Functions | `functions/` | Turn telemetry into facts (health, tilt, compass). Never build a command |
| Vehicle interface | `link/` + `esp32/` | The only code that knows the bytes: frames, packets, CRC, the serial port or a simulated robot |

Rules that keep it simple: a behavior returns a command and never opens a port; a function returns facts and
never sends; `link/` is the only code that builds bytes. The ESP32 decides who owns the radio, so the
operator's stick wins even if the laptop program hangs.

```
cli.py                 every command runs through here
hub.py                 the hub: one robot, LCD window + the 110 ms loop (read, decide, write)
fleet.py               many robots: one Robot (port + RadioLink + Executive) each
fleet_hub.py           the fleet hub: every robot on one screen, select all or some, Get ready / Start / Stop
executive.py           who is in charge of a robot, tick by tick
fleet.json             a saved fleet: robot name -> its OCU's ESP32 port, or "sim" (optional)
behaviors/
  keyboard.py          every control from the keyboard, speeds, stuck-key guard (the default behavior)
  dances.py            wave, nod, salute: timed commands inside a safe arm band
  arm_to.py            an arm joint to an angle, closed loop, learns the joint's speed
  face_heading.py      turn to a compass heading with timed pulses (the compass lags ~2 s)
  recording.py         teach by demonstration: record the keys, replay as "taught: <name>"
  layering.py          layered recording: reset, touch up, record on top while earlier layers replay
  sequence.py          behaviors one after another, as one
functions/
  health.py            latest telemetry: battery, heading, pitch, roll, arm angles, fresh / active
  attitude.py          tilt guard
  compass.py           heading once steady, shortest-turn error
link/
  frame.py             Command (rates, 127 = stop), proven controls, the ASCII command frame
  packet.py            radio packets: envelope, counter, CRC, binary copies, start-up messages
  robot.py             RadioLink: one robot's radio session
  drive_lock.py        reference for the ESP32's boot drive lock
  port.py, sim.py      an ESP32's serial port (and finding paired robots), or a simulated robot
esp32/ocu_passthrough/ the ESP32 firmware: pass-through, laptop takeover, operator override, drive lock
telemetry/             reading telemetry: live field table, the LCD window, log decoder
tools/                 lab tools: baud scan, sniffer, single-move sender
recordings/            taught routines (JSON)
tests/                 no robot needed
docs/                  wiring, protocol, field maps, operator guide, lab tools, how it was solved
```

## Running it

```
pip install pyserial
python -m unittest                              # packets byte for byte, behaviors, executive, fleet: no robot
python cli.py fleet fleet_sim.json              # the fleet hub with three simulated robots: no hardware
python cli.py lcd --drive                       # the hub on a real robot, found over Bluetooth
python cli.py fleet                             # every robot paired over Bluetooth, found by itself
```

Operator guide (keys, routines, recording, the fleet): [docs/HUB.md](docs/HUB.md).
Lab tools (scan, sniff, fields, lcd, decode, send): [docs/LAB_TOOLS.md](docs/LAB_TOOLS.md).

## Docs

| | |
|---|---|
| [HOW_IT_WAS_SOLVED.md](docs/HOW_IT_WAS_SOLVED.md) | The problems in the order they came, and how each was found |
| [OCU_WIRING.md](docs/OCU_WIRING.md) | Inside the OCU, the ESP32, the radio packet format and start-up handshake |
| [TELEMETRY_MAP.md](docs/TELEMETRY_MAP.md) | What each telemetry field means, and the OCU LCD drawn from them |
| [COMMAND_MAP.md](docs/COMMAND_MAP.md) | What each command field means |
| [HUB.md](docs/HUB.md) | Operating one robot or a fleet |
| [LAB_TOOLS.md](docs/LAB_TOOLS.md) | The tools used to find all of the above |

## Hardware

| | |
|---|---|
| Robot | TALON Gen IV, MTRS MK2 MOD2 configuration |
| OCU | DSI-500-1101, FreeWave 2.4 GHz data radio |
| Interface | ESP32-WROOM-32E in the OCU, three-resistor level shifting on the RS-232 radio lines |
| Bench tools | FTDI FT232R USB-RS232 cable, FNIRSI 2C53T scope / multimeter |

## Safety

Robot on blocks, tracks off the ground, arm clear, and someone at the power switch whenever the laptop sends
anything. Both hubs ask for that before they start, and send rest commands when they close.
