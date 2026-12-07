"""Every control from the keyboard. The hub's default: it drives whenever no routine runs.

Left hand drives (WASD). Right hand works the arm in four columns, shoulder outward:
top key = up / open / clockwise, bottom key = down / close / counter-clockwise.

    W / S   drive forward / back      U / J   lower arm up / down     P / ;   gripper open / close
    A / D   turn left / right         I / K   upper arm up / down
    arrows  camera pan / tilt         O / L   wrist CW / CCW          Space   all stop

Shift + a group's top / bottom key = that group's speed up / down, one step per press. Shift never
moves anything. Four groups: drive, lower arm, upper arm, wrist (+ camera). The OCU has one arm
dial for both joints; here each joint has its own, since J and K are separate numbers on the
radio. Every group starts at the middle step each time; speeds are not saved.

The executive sends only proven controls (link/frame.py PROVEN_AXES); unproven keys do nothing.
"""

import sys
from dataclasses import dataclass

from behaviors.base import Behavior
from link.frame import Command

# Offsets from 127 per speed step (5 steps, start at the middle).
#   drive: the OCU's DB9 copy sent +/-46 one step up, +/-56 at mid dial.
#   arm:   60 is what moved K on 2026-12-01; the OCU sends +/-72 at mid dial, +/-127 at fastest.
#   wrist: the OCU sends +/-15 at low, +/-68 at medium dial.
SPEEDS = {
    "drive": (30, 43, 56, 70, 85),
    "lower": (30, 45, 60, 75, 90),      # lower arm (J): ~14 deg/s at 60 (2026-12-04)
    "upper": (30, 45, 60, 75, 90),      # upper arm (K): ~17 deg/s at 60
    "wrist": (15, 40, 68, 90, 110),
}
START_STEP = 2      # index into SPEEDS: the middle of five
# A stuck-key guard, not a travel limit: a full arm sweep takes 5-6 s at the middle speed and
# longer at the slowest, so 3 s cut real moves short (hub logs 2026-12-04: every cut at 3.08 s).
MAX_HOLD_S = 10.0


@dataclass(frozen=True)
class Control:
    name: str        # axis name, as in link/frame.py AXES
    plus: str        # key for the + direction (forward, right, up, CW, open, on)
    plus_label: str
    minus: str       # key for the - direction ("" if none)
    minus_label: str
    group: str       # speed group, or "grip" (no speed)

    @property
    def keys_text(self) -> str:
        return f"{self.plus} / {self.minus}" if self.minus else self.plus

    @property
    def label(self) -> str:
        return f"{self.plus_label} / {self.minus_label}" if self.minus else self.plus_label


CONTROLS = (
    Control("Y", "W", "drive forward", "S", "drive back", "drive"),
    Control("X", "D", "turn right", "A", "turn left", "drive"),
    Control("J", "U", "lower arm up", "J", "lower arm down", "lower"),
    Control("K", "I", "upper arm up", "K", "upper arm down", "upper"),
    Control("B", "O", "wrist CW", "L", "wrist CCW", "wrist"),
    Control("grip", "P", "gripper open", ";", "gripper close", "grip"),
    Control("pan", "RIGHT", "pan right", "LEFT", "pan left", "wrist"),
    Control("tilt", "UP", "tilt up", "DOWN", "tilt down", "wrist"),   # pan and tilt share A: tilt wins
)

# Shift + key: (group, +1 faster / -1 slower)
SPEED_KEYS = {"W": ("drive", 1), "S": ("drive", -1),
              "U": ("lower", 1), "J": ("lower", -1), "I": ("upper", 1), "K": ("upper", -1),
              "O": ("wrist", 1), "L": ("wrist", -1)}

CONTROL_KEYS = frozenset(k for c in CONTROLS for k in (c.plus, c.minus) if k)

VK = {name: ord(name) for name in "WASDUJIKOLPR"}   # R: redo a layer (behaviors/layering.py)
VK.update({";": 0xBA, "LEFT": 0x25, "UP": 0x26, "RIGHT": 0x27, "DOWN": 0x28, "SPACE": 0x20, "SHIFT": 0x10,
           "RETURN": 0x0D})


def read_keys() -> frozenset:
    """Names of the keys held right now (Windows). The hub only calls this while its window is focused."""
    if sys.platform != "win32":
        return frozenset()
    import ctypes
    state = ctypes.windll.user32.GetAsyncKeyState
    return frozenset(name for name, vk in VK.items() if state(vk) & 0x8000)


class Keyboard(Behavior):
    name = "keys"

    def __init__(self):
        super().__init__()
        self.step = {group: START_STEP for group in SPEEDS}
        self.keys = frozenset()
        self.prev = frozenset()
        self.held_since = {}
        self.locked = set()          # controls past their max hold, until their keys are released
        self.all_locked = ""         # reason, while everything waits for all keys up

    # ---- called by the hub every tick, also while a routine runs
    def observe(self, keys: frozenset) -> list:
        """Take this tick's keys. Returns speed changes, e.g. ["arm speed 4/5"]."""
        self.prev, self.keys = self.keys, keys
        changes = []
        if "SHIFT" in keys:
            for key in keys - self.prev:
                if key in SPEED_KEYS:
                    group, delta = SPEED_KEYS[key]
                    new = min(len(SPEEDS[group]) - 1, max(0, self.step[group] + delta))
                    if new != self.step[group]:
                        self.step[group] = new
                        changes.append(f"{group} speed {new + 1}/{len(SPEEDS[group])}")
        return changes

    def wants_control(self) -> bool:
        """A control key is held (not a Shift speed change): the operator takes over from a routine."""
        return "SHIFT" not in self.keys and bool(self.keys & CONTROL_KEYS)

    def speed(self, group: str) -> int:
        return SPEEDS[group][self.step[group]]

    def speeds_text(self) -> str:
        return "   ".join(f"{g} {self.step[g] + 1}/{len(SPEEDS[g])}" for g in SPEEDS)

    def require_release(self, why: str = "release the keys") -> None:
        """Rest until no control key is held, e.g. after an OCU override cut a press short."""
        self.all_locked = why
        self.held_since.clear()

    # ---- the behavior
    def tick(self, health, now: float) -> Command:
        keys = self.keys
        if self.all_locked:
            if keys & CONTROL_KEYS:
                self.reason = f"rest ({self.all_locked})"
                return Command()
            self.all_locked = ""
        if "SPACE" in keys or "SHIFT" in keys:
            self.held_since.clear()
            self.reason = "all stop" if "SPACE" in keys else ""
            return Command()

        fields, moving = {}, []
        for c in CONTROLS:
            direction = (c.plus in keys) - (bool(c.minus) and c.minus in keys)
            if not direction:
                self.held_since.pop(c.name, None)
                self.locked.discard(c.name)
                continue
            start = self.held_since.setdefault(c.name, now)
            if now - start > MAX_HOLD_S:
                self.locked.add(c.name)
            if c.name in self.locked:
                continue
            moving.append(c.plus_label if direction > 0 else c.minus_label)
            fields.update(self._field(c, direction))
        locked = ", ".join(sorted(self.locked))
        self.reason = ", ".join(moving) + (f"  (held too long: {locked}, release)" if locked else "")
        return Command(**fields)

    def _field(self, c: Control, direction: int) -> dict:
        if c.group == "grip":
            return {"grip": direction}
        offset = self.speed(c.group) * direction
        if c.name == "J":           # lower arm: 1 = up, so "up" is below 127
            return {"j": 127 - offset}
        if c.name == "K":           # upper arm: up is below 127
            return {"k": 127 - offset}
        if c.name in ("pan", "tilt"):
            return {"a": 127 + offset, "pan": c.name == "pan"}
        return {c.name.lower(): 127 + offset}
