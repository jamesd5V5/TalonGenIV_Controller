# Command Mapping (OCU Telemetry DB9, pin 2)

The operator's commands as the OCU sends them out of the **Telemetry** DB9 **pin 2**.
Mapped 2026-11-24 by moving one control at a time. Robot status (telemetry) is on pin 3 of the same port: see
[TELEMETRY_MAP.md](TELEMETRY_MAP.md).

## Wiring

| OCU Telemetry DB9 | → | USB-RS232 adapter DB9 |
|---|---|---|
| **Pin 2** (OCU command out) | → | **Pin 2** (RX) |
| **Pin 5** (ground) | → | **Pin 5** (ground) |

Listen only. Leave adapter pin 3 (TX) unconnected.

## Serial settings and frame format

| Item | Value |
|---|---|
| Baud | **38400**, 8N1 |
| Rate | About **9.3 frames per second** (~110 ms), sent all the time |
| Frame | ASCII, 48 bytes, ends with CR LF, no `$` header |
| Field format | Letter first, then value |

Rest frame:

```
U140X127Y127J127K127A127B127C08D01E00004F0L127
```

## Field map

Proportional axes run **1–255 with 127 = centre**. The OCU applies the speed dial before
sending: at a low dial setting full stick gives a smaller swing (arm at about 1/4 dial: 67–188;
at max: 1–255). Switch controls (pan/tilt, wrist) send a fixed value while held,
and **that value is set by the dial** (pan/tilt: ±15 at low, ±68 at medium, ±126 at highest).
The mast has no speed dial: it always sends 025 / 230.
All of these are rate commands (move this way while held), not positions.

Speed dials (none of them is sent as its own field):

| Dial | Scales |
|---|---|
| Drive speed | `X`, `Y` |
| Arm speed | `J`, `K`: slowest = 127 (nothing sent), ~1/4 = ±61, mid = ±72, fastest = ±127 |
| Pan/tilt/wrist speed | `A`, `B` |

| Field | Control | Values | Type |
|---|---|---|---|
| `U` | **Light intensity knob** | 1–255 | Knob (absolute) |
| `X` | Drive left/right | left < 127 < right, 1–255 at full dial. Rest drifts 118–137 | Proportional, scaled by drive dial |
| `Y` | Drive back/forward | back < 127 < forward, 1–255 at full dial | Proportional, scaled by drive dial |
| `J` | Lower arm | **1 = up/extended**, 255 = down/retracted | Proportional, scaled by arm dial |
| `K` | Upper arm | up < 127 < down, 1–255 at full dial | Proportional, scaled by arm dial |
| `A` | Pan/tilt | **E bit 6 on = pan** (left < 127 < right), **off = tilt** (down < 127 < up). 1–253 at highest dial | Switch, scaled by pan/tilt dial |
| `B` | Wrist | **left/CCW < 127 < right/CW**. 1 / 253 at highest dial | Switch, scaled by pan/tilt/wrist dial |
| `C` | Camera select | 1 rear, 2 gripper, 3 front, 4 aux, 8 quad (4-way) | Selector |
| `D` | Camera zoom (likely) | 01 rest; 02 / 03 while held (zoom in / out?); 04 and 11–13 seen with the + / - controls, and they stayed | Partly mapped |
| `E` | Bit flags (decimal) | see below | Bit field |
| `F` | ? | Always 0 | Unknown |
| `L` | Mast | 230 / 127 / 025: on 2026-12-04 the first move (down) sent **230**, then up sent 025, the reverse of the 11-24 note. Check which way it moves before using it | Switch, fixed values (no speed dial) |

### `E` bits

| Bit | Value | Meaning |
|---|---|---|
| 2 | 4 | Always on |
| 6 | 64 | **Pan/tilt select: on = pan, off = tilt** (`A` carries the speed) |
| 7 | 128 | **Gripper open** (while held) |
| 8 | 256 | **Gripper close** (while held). No speed value: the gripper runs at one fixed speed |
| 10 | 1024 | **Lights button** (on while pressed) |
| 12 | 4096 | Turns on every 3rd frame by itself (heartbeat?) |
| 13 | 8192 | **Drive dial at its slowest position** (creep mode). With it on, `X`/`Y` swing ±100, more than one step up (±46) or mid (±56), but the robot barely moves: it creeps and then stops even with the stick held |

## Power-up behaviour (2026-11-24, `logs/sniff_20261124_160624.log`)

- No boot text at 38400.
- About 7 s after OCU power-on: about 1 s of normal frames, then silence.
- About 50 s after power-on: 9 s of a longer frame at ~5/s with extra fields, all at 0:
  `U001V000X082Y127J127K127A127B127C08D01E00004F0G0H0L127M0T0W0Z0S0`.
  `V G H M T W Z S` are not in the normal frame; they could be for other payloads or for a search mode.
- No frames at all while the OCU is booted but not linked. The normal stream runs only when linked.
- **`X` was off centre (082, left) from the first frame, untouched.** At link-up it went to
  **039 with the creep bit on and stayed there**, and the robot turned left. The left command comes from
  the OCU itself (the drive puck reading). A controller of our own should send exactly 127.
- 2026-12-04: still happens, with the OCU alone: the robot spins at power-up until the handle is moved.
  The 12-01 "X029 at rest" was the same stuck value (with a working puck X rests at ~127 at every dial,
  creep included). The ESP32 now holds X at 127 until the stick reads centred once ([OCU_WIRING.md](OCU_WIRING.md), boot drive lock).

## On the radio line (2026-12-04, `logs/sniff_20261204_*`)

Captured on the comms switch lug that carries the OCU's commands, dial at mid unless noted. Same fields and
meanings as above, plus a binary copy of some axes (`link/packet.py`). The laptop rebuilds all 1,788 captured
cycles byte for byte.

| Control | Sent | Binary copy |
|---|---|---|
| Drive fwd / back | `Y` 184–185 / 071 at mid dial; 254–255 full; 227 at slowest (+ creep bit 8192) | `05 04 01 21`: `21 00 <X> <Y>` |
| Turn left / right | `X` 071 / 184–185 at mid. **Stick drifts**: rested at 122, 133, 99, 153 after turns | same packet |
| Lower arm extend / retract | `J` 058 / 197–198 | `01 06 01 31`: `02 <J> <K>` |
| Upper arm | `K` (proven 12-01) | same packet |
| Wrist left / right | `B` 061–062 / 192 | none |
| Pan left / right | `A` 061 / 192 with E bit 64 | none |
| Tilt down / up | `A` 061 / 192 without E bit 64 | none |
| Gripper open / close | E +128 / +256 while held | none |
| Lights | E +1024 while held. `U` = brightness knob (001 low, 254–255 turned up) | none |
| Mast | `L` 230 then 025 (see the field map) | none |

At rest with the drive dial off its slowest notch, `E` = 4100, 4, 4 (no creep bit) and X sits at the stick's own
rest. The 12-01 captures (`X029`, `E` 12292/8196) were taken with the drive dial at slowest. The laptop now sends
X127 and no creep bit.
