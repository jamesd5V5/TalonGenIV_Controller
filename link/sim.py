"""A simulated robot behind a simulated ESP32, so the fleet runs with one real robot on the bench.

It reads the laptop's packet cycles the way the robot does (the ASCII command in the third packet)
and answers with $2001 telemetry lines, the same text the real ESP32 passes on. The motion is rough,
only enough to watch a routine run:
    X turns the heading,  J moves the lower arm h,  K moves the upper arm i.
tip() rolls it past the tilt limit, to show the tilt guard refusing a routine without tipping a real robot.
"""

import re
import time

_COMMAND = re.compile(rb"X(\d{3})Y\d{3}J(\d{3})K(\d{3})")

TELEMETRY_EVERY_S = 0.2     # about the real robot's frame rate
TURN_DEG_S = 30 / 64        # heading change per second, per step of X away from 127
LOWER_DEG_S = 14 / 60       # J067 for 1 s raised h 82 -> 96 on the robot (link/frame.py)
UPPER_DEG_S = 42 / 150      # wave's 2.5 s of K067 moved i ~42 degrees (behaviors/dances.py)
TIPPED_ROLL = 25


class SimRobot:
    def __init__(self, heading: float = 0, lower: float = 52, upper: float = 80, clock=time.perf_counter):
        self.clock = clock
        self.heading, self.lower, self.upper = float(heading), float(lower), float(upper)
        self.roll = 0
        self.x = self.j = self.k = 127          # the last command heard: at rest
        self.last = None
        self.next_frame = 0.0

    def write(self, blob: bytes) -> None:
        heard = _COMMAND.findall(blob)
        if heard:
            self.x, self.j, self.k = (int(v) for v in heard[-1])

    def read(self) -> bytes:
        now = self.clock()
        dt = 0.0 if self.last is None else now - self.last
        self.last = now
        self.heading = (self.heading + (self.x - 127) * TURN_DEG_S * dt) % 360
        self.lower = min(max(self.lower + (127 - self.j) * LOWER_DEG_S * dt, 0), 180)
        self.upper = min(max(self.upper + (self.k - 127) * UPPER_DEG_S * dt, 15), 140)
        if now < self.next_frame:
            return b""
        self.next_frame = now + TELEMETRY_EVERY_S
        return (f"$2001a0b00000c00000d289e{round(self.heading) % 360:03d}f000g{self.roll:03d}"
                f"h{round(self.lower):03d}i{round(self.upper):03d}j000\r\n").encode("ascii")

    def tip(self) -> None:
        """Lean over past the tilt limit, or back to level."""
        self.roll = 0 if self.roll else TIPPED_ROLL

    def close(self) -> None:
        pass
