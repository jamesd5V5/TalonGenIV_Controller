# Operating the robot from the laptop

Two programs drive robots, both through the ESP32 in each robot's OCU ([OCU_WIRING.md](OCU_WIRING.md)).
The ESP32 passes the OCU through until the laptop sends, and gives the radio back to the OCU the moment
the operator touches a control (`# OCU OVERRIDE`), which cancels whatever the laptop was running.

```
python cli.py lcd --drive                       the hub: one robot (found over Bluetooth; click if several)
python cli.py fleet                             the fleet hub: every robot paired over Bluetooth
```

Keep the robot on blocks with the arm clear whenever the laptop sends.

## The hub

The LCD window with controls under it:

- **Keys** drive whenever no routine runs. Only proven controls reach the radio (`PROVEN_AXES` in `link/frame.py`):

  | Keys | Control | Keys | Control |
  |---|---|---|---|
  | W / S | drive forward / back | O / L | wrist CW / CCW |
  | A / D | turn left / right | P / ; | gripper open / close |
  | U / J | lower arm up / down | arrows | camera pan / tilt |
  | I / K | upper arm up / down | Space | all stop |

- **Shift + a group's top/bottom key** changes its speed one step: drive (W/S), lower arm (U/J),
  upper arm (I/K), wrist and camera (O/L). The OCU has one arm dial; here each arm joint has its own. Five steps, every group starts at the middle each time. Shift never moves anything.
- **Hold limit:** 10 s on any one key (a stuck-key guard); then that control rests until you let go.
- **Dropdown + Run** runs one routine once, then the keys drive again:
  - dances: wave, nod, salute (open loop, timed; each first sets the start pose, lower arm h=76
    then upper arm i=80, closed loop on telemetry)
  - upper arm to i=40 / i=90 (closed loop on the elbow angle; stops if the arm isn't moving)
  - face north / turn around (timed turn pulses, judged on a steady compass; ~5 s per try)
  - taught: <name> (your own recordings, see Record below)
- **Record** (teach by demonstration): press Record, drive with the keys, press it again (`Stop rec`)
  and Save it with a name. The status line shows `● REC` while recording. It's saved to `recordings/<name>.json`
  as timed steps (the rest before the first key and after the last is trimmed) and appears in the
  dropdown as `taught: <name>`. A replay sends exactly what the keys sent, speeds included, open
  loop. It is cancelled like any routine and the tilt guard applies. A recording that only drives
  ignores the arm; one that moves the arm stops if i leaves 25..110. Same name = overwrite, so
  re-record on the day (floor and battery change where an open-loop turn ends). Max 120 s.
- **Layers:** after a take, **Layer** resets (drive played backwards: close, not exact, because of track
  startup and the left/right difference; then the lower and upper arm back to their start angles, closed
  loop), you **touch up with the keys**, then **Go** (or Enter): 3-2-1, and the layers so far replay
  while you record the next one. Controls an earlier layer used stay its own; the other keys are yours.
  **Redo** (or R) throws away only the take in progress and resets again. The hub lists the layers on
  one time bar; **click a layer** to redo just that one (Layer or R): every other layer, earlier or
  later, replays while you record it again. Click it again to go back to "new layer on top".
  **▶ Play** previews all layers together (reset to the start pose first, then play; nothing is
  saved; Space, Stop or any key stops it). **Undo layer** drops the last one (or the clicked one), **Save** merges them all into one recording, **Discard** drops everything. Space, Stop or an OCU
  stick drop the take in progress (earlier layers are kept). Camera and gripper have no position
  sensors: put them back by hand before Go if a layer moved them. A saved recording that moves the arm
  first goes back to its start angles when replayed.
- **Tilt guard:** a routine won't start, and a running one stops, if pitch or roll passes 15 degrees.
  The keys still work, so you can always drive back to level.
- The status line shows attitude: `level (p+2 r-1)` or `TILTED (...)`.
- A routine is greyed out, with the reason, if it needs a control that isn't proven. Lights
  is the only unproven one: the robot has no lights, and the hub has no lights key.
- **Stop, Space, or any control key** cancels the routine. A control key drives on the same tick.
  Space also holds everything at rest while held.
- **OCU stick:** the ESP32 gives the OCU the radio and the hub cancels the routine. It never resumes.
  The hub waits for `# OCU RELEASED` (sticks at rest 1.5 s) and for the keys to be let go.
- Keys only count while the hub window is focused. Closing the window sends rest and quits.
- Everything is logged to `logs/hub_<date>_<time>.log`.

## The fleet hub: several robots at once

```
python cli.py fleet                     # every robot paired over Bluetooth, found by itself
python cli.py fleet fleet.json          # the robots a file names
python cli.py fleet fleet_sim.json      # three simulated robots, no hardware
```

Each robot has its own OCU, paired with it by radio as stock, and its own ESP32 in that OCU. Each ESP32
is named `OCU-<id>` over Bluetooth (`ROBOT_ID` in `esp32/ocu_passthrough/ocu_passthrough.ino`, set before
flashing). Pair each one once in Windows Bluetooth settings. With no file, `fleet` looks up every paired
device named `OCU-<id>` and its COM port (Windows records both; nothing is opened to find them), connects
to each, and skips any it can't reach, e.g. one whose OCU is off. The window has one panel per robot it
reached. It finds robots when it starts: to pick up one switched on later, close it and run it again.

A file names the robots instead: robot id -> COM port, or `"sim"` for a simulated robot (`link/sim.py`):

```json
{ "1387": "COM7", "2445": "sim", "1365": "sim" }
```

- One panel per robot: tick box, its own routine dropdown, LCD, link state (`linked`,
  `OCU has the radio`, `no telemetry`), who is in charge, and the telemetry line.
- **All / None** selects robots. The bar's dropdown sets every selected robot's dropdown at once;
  then change any robot's own: wave on 1387, nod on 2445, salute on 1365.
- **Get ready** starts each selected robot's routine: each gets into its start pose at its own pace
  and holds still there. The button counts them in (`Getting ready 1/3`) and turns into a green
  **Start** when every one is in position. **Start** (or Enter) lets them all go on the same tick,
  then the button is Get ready again. A routine that goes to a goal (arm to an angle, a heading)
  has no start pose to hold and goes at Get ready. A robot that refuses or is stopped is not
  waited for.
- Every robot keeps its own executive: a tilted robot refuses and says why while the others go, and
  an OCU stick cancels only that robot's routine.
- **Stop** cancels the selected robots' routines; **Stop all** (or Space) cancels every robot's.
- **Tip** (simulated robots only) leans it past the tilt limit, to show the guard refusing.
- The fleet hub runs routines; driving by keyboard and recording stay in the single-robot hub.
- Logged to `logs/fleet_<date>_<time>.log`. Closing the window sends rest to every robot.
- If a robot's Bluetooth link stalls, the hub says so ("Bluetooth stalled: ...") and skips that
  cycle instead of freezing; Stop and closing the window keep working (both hubs).
