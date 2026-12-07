"""Tip-over guard from pitch (f) and roll (g). A Function: it reports, the executive acts.

The executive refuses to start a routine while this reports a problem, and stops a running one
once the problem is confirmed: CONFIRM_FRAMES telemetry frames in a row. One frame is not enough:
on 2026-12-04 a single pitch +20 reading right after a fast spin stopped "face north", and the
robot had not rocked (logs/spin_20261204_140404_face-north.log). The keys still drive, so the
operator can always get the robot back to level.
"""

TILT_LIMIT_DEG = 15     # the map saw -20..+26 with one side lifted by hand; normal ground is a few degrees
CONFIRM_FRAMES = 2      # consecutive frames over the limit before a running routine is stopped (~0.6 s)


def tilt_problem(health) -> str:
    """Why it is unsafe to run a routine right now, or "" if level enough (or no reading yet)."""
    if health.pitch is None or health.roll is None:
        return ""
    worst = []
    if abs(health.pitch) > TILT_LIMIT_DEG:
        worst.append(f"pitch {health.pitch:+d}")
    if abs(health.roll) > TILT_LIMIT_DEG:
        worst.append(f"roll {health.roll:+d}")
    return f"tilted ({', '.join(worst)}, limit {TILT_LIMIT_DEG})" if worst else ""


class TiltGuard:
    """The executive's guard. guard(health): the confirmed problem; guard.instant(health): this frame's."""

    def __init__(self):
        self.over = 0               # consecutive frames over the limit
        self.last_frame = None

    def instant(self, health) -> str:
        return tilt_problem(health)

    def __call__(self, health) -> str:
        why = tilt_problem(health)
        if health.frames != self.last_frame:
            follows = self.last_frame is not None and health.frames == self.last_frame + 1
            self.over = (self.over + 1 if follows else 1) if why else 0
            self.last_frame = health.frames
        return why if self.over >= CONFIRM_FRAMES else ""


def describe(health) -> str:
    """Short text for the window, e.g. "level (p+2 r-1)" or "TILTED (p+18 r-1)"."""
    if health.pitch is None or health.roll is None:
        return "attitude ?"
    word = "TILTED" if tilt_problem(health) else "level"
    return f"{word} (p{health.pitch:+d} r{health.roll:+d})"
