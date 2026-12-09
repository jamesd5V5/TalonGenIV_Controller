"""Read robot telemetry and report facts. A Function: this module never builds a command."""

import re
from dataclasses import dataclass

# $2001 ... d<battery> e<heading> f<pitch> g<roll> h<lower arm> i<upper arm> j ...
# Pitch and roll read 006 / -19 (sign + 2 digits when negative), logs from 2026-11-23.
# The header's last digit differs by robot: $2001 from 1387 and 1365, $2000 from 2445.
HEADER_RE = re.compile(rb"\$200\d")
TELEM_RE = re.compile(
    HEADER_RE.pattern + rb".*?d(?P<d>-?\d+)e(?P<e>-?\d+)f(?P<f>-?\d+)g(?P<g>-?\d+)h(?P<h>-?\d+)i(?P<i>-?\d+)j")


def telemetry_line(line: bytes) -> bytes | None:
    """The telemetry frame in one received line, from its $200x header on, or None."""
    m = HEADER_RE.search(line)
    return line[m.start():] if m else None
STALE_S = 2.0


@dataclass
class Health:
    battery: str | None = None
    heading: int | None = None       # e, compass degrees 0..359
    pitch: int | None = None         # f, + = nose up
    roll: int | None = None          # g, + = right side up
    lower_deg: int | None = None     # h
    upper_deg: int | None = None     # i
    at: float | None = None          # when the last frame arrived
    frames: int = 0                  # frames so far: a Function can tell a new reading from an old one

    def fresh(self, now: float) -> bool:
        return self.at is not None and now - self.at < STALE_S

    def active(self, now: float) -> bool:
        """The robot is taking commands. d=000 means the link is up but the robot is not."""
        return self.fresh(now) and self.battery not in (None, "000")

    def has(self, field: str) -> bool:
        return {
            "d": self.battery, "e": self.heading, "f": self.pitch, "g": self.roll,
            "h": self.lower_deg, "i": self.upper_deg,
        }.get(field) is not None


def summary(health: Health, now: float) -> str:
    """One line for the operator, e.g. "ACTIVE  battery 289  heading 132  level (p+0 r+6)  arms h=52 i=80"."""
    from functions.attitude import describe as attitude
    if health.at is None:
        return "waiting for telemetry"
    state = "ACTIVE" if health.active(now) else "not taking commands"
    return (f"{state}  battery {health.battery}  heading {health.heading}  {attitude(health)}  "
            f"arms h={health.lower_deg} i={health.upper_deg}" + ("" if health.fresh(now) else "  (old)"))


def ingest(buf: bytes, health: Health, now: float) -> bytes:
    """Fold the latest $2001 frame in buf into health. Returns the unparsed tail."""
    last = None
    for last in TELEM_RE.finditer(buf):
        pass
    if last:
        health.battery = last["d"].decode()
        health.heading = int(last["e"])
        health.pitch = int(last["f"])
        health.roll = int(last["g"])
        health.lower_deg = int(last["h"])
        health.upper_deg = int(last["i"])
        health.at = now
        health.frames += 1
        buf = buf[last.end():]
    if len(buf) > 2000:
        buf = buf[-2000:]
    return buf
