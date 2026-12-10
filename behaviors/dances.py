"""Programmed dances: timed lists of Commands. Any control; a dance is greyed out until all of its are proven.

Each step is (seconds, Command). Rates, not positions: an open-loop dance drifts, so every
dance stops if the elbow angle i leaves a safe band. It waits for live telemetry before the
first step, and stops if telemetry goes stale.

A timed dance only fits the band from the right start: wave raises the arm ~42 degrees first,
so from i=40 it would hit the floor (2026-12-04: salute from i=40 stopped at i=24). So each
dance first puts the arm in START_POSE, closed loop (lower arm h, then upper arm i, as a taught
recording does), unless both joints are already within START_WINDOW. The same pose on every robot
makes a fleet dance look the same everywhere.
In a fleet run the dance then holds at rest until every robot is in position (sync(), fleet.py).
"""

from behaviors.base import Behavior
from link.frame import Command

# i reads 15..119 across the arm's travel (docs/TELEMETRY_MAP.md). Stop ~10 degrees short of
# each end, so a dance quits before the joint reaches its end stop. A start outside the band fails at once.
I_MIN = 25
I_MAX = 110
# A taught recording only repeats what the operator did by hand: any angle the sensor reports.
# (2026-12-04: the operator often starts with the upper arm at i=125..140, above the dance band.)
SENSOR_BAND = (0, 180)
# A replay is open loop, so a robot whose arm runs faster than the one it was taught on can fold in
# on itself (high i = folded; 1387 jammed at i=147 on 2026-12-09): stop short of that. No lower
# limit: with the arm raised high, i reads below 0 (a taught spin went to i=-7, as recorded).
FOLD_LIMIT = 140
REPLAY_BAND = (-180, FOLD_LIMIT)

START_I = 80          # the dances' starting pose: wave dips ~45 degrees, back up to here
START_H = 76          # lower arm: where the robots sat on 2026-12-08, mid-travel (h reads 52..109)
START_POSE = {"h": START_H, "i": START_I}
START_WINDOW = 10     # already this close: dance from here

UP = Command(k=127 - 60)
DOWN = Command(k=127 + 60)
REST = Command()

DANCES = {
    "wave": [(2.5, UP), (2.5, DOWN)],
    "nod": [(0.6, UP), (0.6, DOWN)] * 4,
    "salute": [(2.0, UP), (1.5, REST), (2.0, DOWN)],
}


def command_at(steps, t: float) -> Command:
    """The command a step list sends t seconds in (rest after its end)."""
    for sec, cmd in steps:
        if t < sec:
            return cmd
        t -= sec
    return REST


class Dance(Behavior):
    """Timed steps. If they move the arm (J or K): the i band applies, and with a start pose
    ({"h": .., "i": ..}) the arm first goes there. A dance that only drives or turns ignores the arm.
    start=None: start from wherever the arm is (a taught recording sets its own pose first)."""

    timed = True

    def __init__(self, name: str, steps=None, start: dict | None = START_POSE,
                 band: tuple = (I_MIN, I_MAX)):
        super().__init__()
        self.band = band
        self.start_pose = dict(start) if start else None
        self.name = name
        self.steps = list(steps if steps is not None else DANCES[name])
        if not self.steps or any(sec <= 0 for sec, _ in self.steps):
            raise ValueError("a dance needs steps with seconds > 0")
        self.duration = sum(sec for sec, _ in self.steps)
        self.needs_axes = frozenset().union(*(cmd.axes() for _, cmd in self.steps))
        self.uses_arm = bool(self.needs_axes & {"J", "K"})
        if not self.uses_arm:
            self.start_pose = None
        if self.start_pose:
            self.needs_axes |= {"J" if letter == "h" else "K" for letter in self.start_pose}
        self.needs_telemetry = frozenset({"i"} | set(self.start_pose or ())) if self.uses_arm else frozenset()
        self.limits = {"i": band} if self.uses_arm else {}
        self.t0 = None

    def start(self, now: float) -> None:
        super().start(now)
        self.t0 = None
        self.approach = None          # to the start pose, if the arm starts too far away

    def tick(self, health, now: float) -> Command:
        if self.t0 is None:
            if not health.active(now) or (self.uses_arm and not all(
                    health.has(letter) for letter in self.needs_telemetry)):
                self.reason = f"{self.name}: waiting for telemetry"
                return REST
            if self.approach is None and self.start_pose and self._off_pose(health):
                from behaviors.arm_to import back_to    # arm_to imports the band from here
                from behaviors.sequence import Sequence
                self.approach = Sequence("start pose", back_to(self.start_pose))
                self.approach.start(now)
            if self.approach is not None and self.approach.status == "running":
                cmd = self.approach.tick(health, now)
                if self.approach.status == "failed":
                    self.status = "failed"
                    self.reason = f"moving to start {self._pose_text()}: {self.approach.reason}"
                    return REST
                if self.approach.status == "running":
                    self.reason = f"{self.name}: to start {self._pose_text()}, {self.approach.reason}"
                    return cmd
            if self.gate is not None and not self.gate():
                self.reason = f"{self.name}: in position, {getattr(self.gate, 'why', 'waiting')}"
                return REST
            self.t0 = now
        if not health.active(now):
            self.status = "failed"
            self.reason = "telemetry lost"
            return REST
        lo, hi = self.band
        if self.uses_arm and (health.upper_deg is None or not (lo <= health.upper_deg <= hi)):
            self.status = "failed"
            self.reason = f"upper arm angle i={health.upper_deg} left {lo}..{hi}"
            return REST
        elapsed = now - self.t0
        if elapsed >= self.duration:
            self.status = "done"
            self.reason = "finished"
            return REST
        self.reason = f"{self.name} {elapsed:.1f} / {self.duration:.1f} s"
        return command_at(self.steps, elapsed)

    def _off_pose(self, health) -> bool:
        now_at = {"h": health.lower_deg, "i": health.upper_deg}
        return any(abs(now_at[letter] - target) > START_WINDOW for letter, target in self.start_pose.items())

    def _pose_text(self) -> str:
        return " ".join(f"{letter}={target}" for letter, target in self.start_pose.items())
