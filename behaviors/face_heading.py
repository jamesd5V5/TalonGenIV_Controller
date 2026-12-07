"""Turn in place to a compass heading. Closed loop on e, through the compass Function.

Turning right makes e go up (docs/TELEMETRY_MAP.md: 151 -> 213 turning right); X above 127
is right (docs/COMMAND_MAP.md). Turning (X) was proven on the radio line on 2026-12-04.

The compass is too slow to steer by live (functions/compass.py: ~1 update a second, 1.5..2 s
late). On 2026-12-04 the first version steered its first turn by the live reading, overshot
north by ~100 degrees, then declared "done" 34 degrees off. So:

  1. Wait until the compass is steady, robot at rest. That is the start heading.
  2. Every turn is a timed pulse, never steered by the reading. The first one, with the turn rate
     unknown, aims for FIRST_SHARE of the error at RATE_GUESS.
  3. Stop, wait until the compass is steady again, judge. Learn the turn rate from what that pulse
     really did (settled degrees / seconds turning); the next pulse aims for PULSE_SHARE.

The tracks barely move for the first ~0.8 s of a pulse (2026-12-04 spin tests: 3.6 s turned 124
degrees, 1.3 s only 21, 1.1 s 14: about 45 deg/s after 0.8 s). So each pulse is DEAD_S plus the
turning time, and the rate is learned from the time after DEAD_S. If a pulse overshoots (the
robot's startup is quicker than DEAD_S), later pulses are halved and the assumed dead time
shrinks, so even the shortest pulse can land inside TOLERANCE.
"""

from behaviors.base import Behavior
from functions.compass import Compass, heading_error
from link.frame import Command

TURN = 30             # offset from 127 (drive speed 1 of 5): slower stops, smaller overshoots
TOLERANCE = 10        # degrees, judged only on a steady compass
RATE_GUESS = 25.0     # deg/s at TURN before any pulse is measured (12-04 at 43: ~25 left .. ~50 right)
FIRST_SHARE = 0.6     # first pulse aims for 60% of the error: safe even if the robot turns at 50 deg/s
PULSE_SHARE = 0.8     # later pulses: 80%, undershoot rather than overshoot
DEAD_S = 0.7          # start of every pulse that hardly turns (track startup)
MIN_TURN_S = 0.15     # turning time beyond DEAD_S, at least
# At most this much turning per pulse (beyond the dead time). On 12-04 a 4.3 s pulse turned ~210
# degrees: the compass is not linear, so a rate learned in one sector can be 3x off in another.
MAX_TURN_S = 2.0
MAX_TRIES = 14
TIMEOUT_S = 150.0     # each try is a pulse plus ~4-5 s for the compass to settle


class FaceHeading(Behavior):
    needs_axes = frozenset({"X"})
    needs_telemetry = frozenset({"e"})

    def __init__(self, target: int | None = None, turn_by: int | None = None, name: str | None = None):
        super().__init__()
        if (target is None) == (turn_by is None):
            raise ValueError("give target (absolute) or turn_by (relative)")
        self.fixed_target, self.turn_by = target, turn_by
        self.name = name or (f"face {target}" if target is not None else f"turn {turn_by:+d}")
        self.compass = Compass()

    def start(self, now: float) -> None:
        super().start(now)
        self.t0 = None
        self.target = self.fixed_target
        self.tries = 0
        self.rate = None            # deg/s at TURN, learned from each pulse
        self.damp = 1.0             # halved after each overshoot
        self.dead = DEAD_S          # shrinks after each overshoot
        self.compass.reset(now)
        self.state = "settling"

    def _fail(self, why: str) -> Command:
        self.status, self.reason = "failed", why
        return Command()

    def _learn(self, here: int) -> None:
        moved = abs(heading_error(here, self.turn_from))
        if moved >= 5:
            sample = moved / max(0.2, self.pulse_s - self.dead)
            self.rate = sample if self.rate is None else (self.rate + sample) / 2
        else:                       # hardly moved: the pulse was mostly startup, give it more
            self.dead = min(1.5, self.dead + 0.3)

    def tick(self, health, now: float) -> Command:
        self.compass.update(health, now)
        if self.t0 is None:
            if not health.active(now) or not self.compass.steady(now):
                self.reason = f"{self.name}: waiting for a steady compass"
                return Command()
            self.t0 = now
            if self.target is None:
                self.target = (self.compass.heading() + self.turn_by) % 360
        if not health.active(now):
            return self._fail("telemetry lost")
        if now - self.t0 > TIMEOUT_S:
            return self._fail(f"did not reach heading {self.target} in {TIMEOUT_S:.0f} s")

        if self.state == "settling":
            if not self.compass.steady(now):
                self.reason = f"{self.name}: waiting for the compass to settle ({health.heading})"
                return Command()
            here = self.compass.heading()
            if self.tries:
                self._learn(here)
            err = heading_error(self.target, here)
            if self.tries and abs(err) > TOLERANCE and (err > 0) != (self.turn_sign > 0):
                self.damp *= 0.5            # went past the target
                self.dead = max(0.1, self.dead * 0.6)
            if abs(err) <= TOLERANCE:
                self.status, self.reason = "done", f"heading {here} (target {self.target})"
                return Command()
            self.tries += 1
            if self.tries > MAX_TRIES:
                return self._fail(f"still {err:+d} deg off after {MAX_TRIES} tries")
            share, rate = (FIRST_SHARE, RATE_GUESS) if self.rate is None else (PULSE_SHARE, self.rate)
            self.pulse_s = self.dead + min(MAX_TURN_S, max(MIN_TURN_S, abs(err) * share / rate * self.damp))
            self.state, self.turn_start, self.turn_from = "turning", now, here
            self.turn_sign = 1 if err > 0 else -1

        if now - self.turn_start >= self.pulse_s:
            self.state = "settling"
            self.compass.reset(now)
            return Command()
        self.reason = (f"{self.name}: turning {'right' if self.turn_sign > 0 else 'left'} "
                       f"{self.pulse_s:.1f} s (try {self.tries}), "
                       f"{abs(heading_error(self.target, self.turn_from))} deg to go")
        return Command(x=127 + TURN * self.turn_sign)
