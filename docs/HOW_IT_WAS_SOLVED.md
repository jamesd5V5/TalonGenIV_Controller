# How it was solved

Starting point: a TALON Gen IV robot and its stock OCU from a government auction, a 2000s-era manual that
doesn't cover the OCU's serial ports, and no schematic. In about two weeks (Nov 20 to Dec 4, 2026) the
project went from that to a laptop driving every control through the OCU's own radio, with closed-loop
behaviors and a safety override. This is the order the problems came in, and how each was found.

## 1. No data on the OCU's DB9 ports, unknown settings
- **Problem:** two undocumented DB9 ports. Nothing readable at any baud rate.
- **How:** wrote a baud-rate scanner (`cli.py scan`) that listens at every common rate and scores how much
  of what arrives is printable text. Only 38400 made sense. The scope agreed: one bit was ~26 µs wide.
- **Result:** 38400 8N1. ASCII telemetry about 3 times a second, and a copy of the commands 9 times a second.

## 2. Listening on the Telemetry port killed the robot link
- **Problem:** plugging the laptop in made the OCU drop the link.
- **How:** one pin at a time with a multimeter, then a 10 kΩ series tap. The DB9's **pin numbers had been
  read mirrored**, so the "ground" wire was really on pin 1. Opening the OCU later showed pin 1 goes straight
  to the radio's setup pin: grounding it puts the radio in setup mode.
- **Lesson:** listen with RX + ground only, check numbering against the connector face, and measure before
  trusting a pinout.

## 3. What do the telemetry and command fields mean?
- **Problem:** frames like `$2001a0b00000c00000d288e159f001...W256` with no documentation.
- **How:** move one thing at a time (one arm, lift one side, drive forward, swap batteries) while a live
  field table (`cli.py fields`) highlights what changed, with marks typed into the log.
- **Result:** battery, heading, pitch, roll, both arm angles, distance, hour meter, arm motor current
  ([TELEMETRY_MAP.md](TELEMETRY_MAP.md)), and every command field ([COMMAND_MAP.md](COMMAND_MAP.md)). A window
  that redraws the OCU's LCD from those fields (`cli.py lcd`) matched the real one side by side.

## 4. The DB9 ports can't send commands
- **How:** a loopback test (adapter TX jumpered to its RX) proved the adapter sent correctly, so the port
  itself ignored input. A full voltage map showed every DB9 pin is driven by the OCU.
- **Decision:** the only way in is inside the OCU, on the line that feeds the radio.

## 5. Finding the radio line with no schematic
- **How:** photos, then continuity tracing: the FreeWave radio's 10-pin header, its data wires to the
  RF/Fiber comms switch, and all 12 switch lugs ([OCU_WIRING.md](OCU_WIRING.md)).
- **Decision:** an ESP32 with Classic Bluetooth (a normal COM port on Windows), not a BLE-only board.

## 6. The radio lines were RS-232, not 3.3 V logic
- **Problem:** the plan assumed TTL. An ESP32 pin on a ±5.5 V line can be damaged.
- **How:** measured every lug before connecting anything: -5.5 V idle.
- **Fix:** a three-resistor network (47k / 22k / 47k) maps ±5.5 V to ~0.4–3.0 V, with the UART inverted
  in software. The radio turned out to accept the ESP32's inverted 0 / 3.3 V output, so no MAX3232.

## 7. The radio line carried binary packets, not plain text
- **How:** split the stream on the `0x2A` start byte, worked out the length byte, a 16-bit counter and a
  2-byte checksum, then **tried common CRC-16 variants until one matched every packet**: CRC-16/XMODEM.
  Also found the escape rule (`2A` inside a packet is sent as `5C 2A`).
- **Proof:** the encoder rebuilt every captured packet byte for byte before the laptop sent a single one.

## 8. Perfect packet copies were ignored: the robot needs a session start
- **How:** recorded the line from OCU power-on: a `FIRE` heartbeat every 3 s, a sequence of short text
  messages after link-up, and the counter starting at 0000. The laptop now replays that start-up.
- **Side discovery:** a capture of a failed boot showed the OCU sending its packets without the envelope and
  CRC. That is why the stock OCU sometimes needs a power cycle to link.

## 9. Hours of ignored commands: the wrong wire (the biggest lesson)
- **Problem:** every laptop send failed, even exact copies with boot timing.
- **How:** a relay test (pass the OCU's own bytes through the laptop) received 0 bytes, and the "empty" lug
  still carried packets that followed the sticks. That contradiction meant the wires weren't what we
  thought. A continuity check proved the unscrewed wire was the radio's input, not the OCU's output: we had
  been using two names for the same wire.
- **Lesson:** when results stop making sense, re-check the physical assumptions with a measurement, and
  agree on names before giving wiring instructions.

## 10. The arm only twitched
- **How:** lined up the second packet of each cycle against the stick values in captures. It carries the arm
  values again, with a check byte. The laptop had sent "rest" there while the text frame said "move".
- **Fix:** worked out the encoding (it matched 629 of 630 captured cycles); later the same for the drive copy.

## 11. Sharing the radio with the operator, safely
- **Problem:** the laptop needs the radio, but the operator's sticks must always win.
- **Fix:** the ESP32 passes the OCU through unless the laptop is sending, and hands the radio back the moment
  an OCU control is touched (`# OCU OVERRIDE`). On the laptop, the executive cancels the running routine and
  never resumes it. Rule: the ESP32 decides who owns the radio, so an OCU stick wins even if the laptop hangs.

## 12. The robot spun by itself at power-up
- **How:** captures showed the OCU sending X082 / X039 (turn left) with the stick untouched, until the stick
  was moved once. It was the OCU's own drive puck, not the laptop.
- **Fix:** the ESP32 holds X at 127 until the stick reads centred once (boot drive lock). The rewrite was
  written and tested in Python first (`link/drive_lock.py`); the ESP32 checks its C++ copy against vectors
  from it at every boot.

## 13. "Turn to north" overshot by 100 degrees
- **How:** logs showed the compass updates about once a second and lags the robot by 1.5–2 s, and isn't
  linear across sectors. Steering by the live reading can't work.
- **Fix:** `face_heading` uses timed pulses, waits for a steady compass, learns the turn rate from each pulse.
  For moves that must look the same every time, teach by demonstration instead: record what the keys sent
  and replay it (`behaviors/recording.py`, with layers in `behaviors/layering.py`).

## 14. One bad tilt reading stopped a routine
- **How:** a single pitch +20 frame right after a fast spin; the robot hadn't rocked.
- **Fix:** the tilt guard refuses to start a routine on one bad frame, but stops a running one only after two
  frames in a row (`functions/attitude.py`). The keys are never blocked, so the operator can always drive out.

## Techniques
- **Measure before connecting:** voltage map of every pin, idle levels, continuity.
- **One variable at a time:** move one control, mark the log, see which field changes.
- **Log everything:** every capture saved with timestamps, so analysis happens offline.
- **Proof by reconstruction:** an encoder that rebuilds captured packets byte for byte before sending anything.
- **Isolation tests:** loopback (is the adapter fine?), relay (does the laptop's output reach the radio?).
- **Safety by design:** robot on blocks; only proven controls reach the radio; routines need live telemetry;
  tilt guard; hold limits on keys; rest frames on exit; operator override in hardware.
- **AI-assisted development:** built with Claude Code as a pair programmer. Measurements, wiring and every
  test on the robot were done by hand; the logs from each session went back into the next change.
