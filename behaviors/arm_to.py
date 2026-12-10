"""An arm joint to an angle. Closed loop: it steers by telemetry, unlike the dances.

    upper arm (K) to an elbow angle i     ArmTo(40), JointTo("K", 40)
    lower arm (J) to a shoulder angle h   JointTo("J", 90)

Measured on the robot:
  - K (2026-12-02 arm logs, 10,830 frames): K067 (arm up) makes i FALL about 17 deg/s, K187 makes
    it RISE about 17 deg/s.
  - J (2026-12-04 send test): J067 for 1 s raised h 82 -> 96, about 14 deg/s. J below 127 raises h.
  - i is measured relative to the lower arm: moving J changes i by the same amount the other way.
    To set both, move J first, then K.

Telemetry comes every ~0.3 s and the loop adds a tick, so the joint keeps going ~6 degrees after we
decide to stop. So the first move stops LEAD degrees early, rests, and waits for a fresh reading.
That move also measures how fast this joint really moves; each correction after it is a short
timed pulse sized from that speed (steering by the reading would stop at once, since the leftover
error is already inside LEAD).
"""

from behaviors.base import Behavior
from behaviors.dances import I_MAX, I_MIN, SENSOR_BAND
from link.frame import Command

SPEED = 60            # offset from 127; 60 moves the arm, 32 did not (2026-12-01)
PULSE_SHARE = 0.8     # a correction aims for 80% of the remaining error: undershoot, never overshoot
MIN_PULSE_S = 0.12
TOLERANCE = 5         # done when within this many degrees, after settling
LEAD = 6              # stop this early while moving
SETTLE_S = 0.8        # rest this long, then wait for a new frame, before judging
MAX_NUDGES = 4
STALL_S = 3.0         # moving this long with the angle changing < 2 degrees: the joint isn't moving
# (was 1.5 s: on 2026-12-09 robot 1365's telemetry came in lumps, gaps of ~1 s, and a joint that was
# moving read as stuck)
TIMEOUT_S = 25.0

# axis -> (joint name, telemetry letter, Health field, command field, sign, rate guess deg/s)
# sign: the command offset that makes the angle RISE (+1: above 127, -1: below 127).
JOINTS = {
    "K": ("upper arm", "i", "upper_deg", "k", +1, 17.0),
    "J": ("lower arm", "h", "lower_deg", "j", -1, 14.0),
}


class JointTo(Behavior):
    def __init__(self, axis: str, target: int):
        super().__init__()
        self.joint, self.letter, self.health_field, self.field, self.sign, self.rate_guess = JOINTS[axis]
        lo, hi = SENSOR_BAND
        if not lo <= target <= hi:
            raise ValueError(f"target must be inside {lo}..{hi} for the {self.joint}")
        self.needs_axes = frozenset({axis})
        self.needs_telemetry = frozenset({self.letter})
        self.target = target
        self.name = f"{self.joint} to {self.letter}={target}"
        self.t0 = None

    def start(self, now: float) -> None:
        super().start(now)
        self.t0 = None
        self.state = "moving"
        self.nudges = 0
        self.rate = self.rate_guess

    def _angle(self, health):
        return getattr(health, self.health_field)

    def _move(self, a: int, now: float) -> None:
        self.state = "moving"
        self.move_start, self.move_from, self.move_err = now, a, abs(self.target - a)

    def _settle(self, health, now: float) -> Command:
        self.state = "settling"
        self.settle_start, self.settle_frame = now, health.frames
        self.moved_s = now - self.move_start
        return Command()

    def _fail(self, why: str) -> Command:
        self.status, self.reason = "failed", why
        return Command()

    def tick(self, health, now: float) -> Command:
        L = self.letter
        if self.t0 is None:
            if not health.active(now) or self._angle(health) is None:
                self.reason = f"{self.name}: waiting for telemetry"
                return Command()
            self.t0 = now
            self._move(self._angle(health), now)
        if not health.active(now):
            return self._fail("telemetry lost")
        a = self._angle(health)
        if now - self.t0 > TIMEOUT_S:
            return self._fail(f"did not reach {L}={self.target} in {TIMEOUT_S:.0f} s ({L}={a})")
        err = self.target - a            # > 0: the angle must rise

        if self.state == "settling":
            if now - self.settle_start < SETTLE_S or health.frames == self.settle_frame:
                self.reason = f"{self.name}: settling, {L}={a}"
                return Command()
            if self.nudges == 0 and self.moved_s > 0 and abs(a - self.move_from) >= 5:
                self.rate = abs(a - self.move_from) / self.moved_s     # this joint's real speed
            if abs(err) <= TOLERANCE:
                self.status, self.reason = "done", f"{L}={a} (target {self.target})"
                return Command()
            self.nudges += 1
            if self.nudges > MAX_NUDGES:
                return self._fail(f"still {err:+d} off after {MAX_NUDGES} nudges ({L}={a})")
            self._move(a, now)

        # moving
        elapsed = now - self.move_start
        if self.nudges:                                # a correction: timed pulse
            if elapsed >= max(MIN_PULSE_S, self.move_err * PULSE_SHARE / self.rate):
                return self._settle(health, now)
        elif abs(err) <= LEAD:                         # first move: stop LEAD early
            return self._settle(health, now)
        if elapsed > STALL_S and abs(a - self.move_from) < 2:
            return self._fail(f"{self.joint} not moving ({L} stuck at {a}): at a limit, or no link")
        self.reason = f"{self.name}: {L}={a}, {abs(err)} to go"
        direction = 1 if err > 0 else -1
        return Command(**{self.field: 127 + SPEED * self.sign * direction})


def back_to(pose: dict) -> list:
    """Moves that put the arm back to pose, e.g. {"h": 82, "i": 40}: lower arm first, since i is
    measured relative to the lower arm."""
    lo, hi = SENSOR_BAND
    return [JointTo(axis, max(lo, min(hi, pose[letter]))) for axis, letter in (("J", "h"), ("K", "i"))
            if letter in pose]


class ArmTo(JointTo):
    """Upper arm (K) to an elbow angle i, inside the dances' safe band."""

    def __init__(self, target: int):
        if not I_MIN <= target <= I_MAX:
            raise ValueError(f"target must be inside the safe band {I_MIN}..{I_MAX}")
        super().__init__("K", target)
        self.name = f"upper arm to i={target}"
