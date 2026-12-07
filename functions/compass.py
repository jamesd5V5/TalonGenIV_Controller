"""Compass heading from e, judged only once it has stopped changing. A Function: it reports facts.

On the robot (logs/hub_20261204_135411.log) the heading in telemetry is slow:
  - it changes only about once a second; the frames in between repeat the old value
  - it lags the robot by 1.5..2 s: a turn started at 99.0 s first showed at 101.0 s, and after a
    stop at 88.2 s it read 357 for 1.5 s before catching up to the real 326
So a reading taken while turning, or just after, says where the robot WAS. A behavior stops,
calls reset(now), and waits for steady(now): at least REST_S since the stop, and no change of
more than STEADY_DEG over the last STEADY_S.
"""

import math

REST_S = 3.0          # at least this long after stopping (covers the ~2 s lag)
STEADY_S = 2.0        # ...and the heading unchanged this long (two compass updates)
STEADY_DEG = 4


def heading_error(target: float, heading: float) -> int:
    """Degrees to turn from heading to target, -180..+180. Positive = turn right (e goes up)."""
    return int(round((target - heading + 180) % 360 - 180))


def circular_mean(headings) -> int:
    """350 and 10 average to 0, not 180."""
    s = sum(math.sin(math.radians(h)) for h in headings)
    c = sum(math.cos(math.radians(h)) for h in headings)
    return int(round(math.degrees(math.atan2(s, c)))) % 360


class Compass:
    def __init__(self):
        self.readings = []            # (time, heading) of each new telemetry frame since reset
        self.since = None
        self.last_frame = -1

    def update(self, health, now: float) -> None:
        """Take a new telemetry frame, once. Call every tick."""
        if health.heading is None or health.frames == self.last_frame:
            return
        self.last_frame = health.frames
        self.readings.append((now, health.heading % 360))

    def reset(self, now: float) -> None:
        """The robot just stopped (or is about to be judged): forget older readings."""
        self.readings = []
        self.since = now

    def steady(self, now: float) -> bool:
        if self.since is None or now - self.since < REST_S or not self.readings:
            return False
        before = [h for t, h in self.readings if t <= now - STEADY_S]
        if not before:
            return False              # no reading old enough to cover the whole window
        window = [before[-1]] + [h for t, h in self.readings if t > now - STEADY_S]
        last = window[-1]
        return all(abs(heading_error(h, last)) <= STEADY_DEG for h in window)

    def heading(self) -> int | None:
        """Mean of the readings in the steady window, or the latest reading."""
        if not self.readings:
            return None
        t_last = self.readings[-1][0]
        return circular_mean([h for t, h in self.readings if t >= t_last - STEADY_S])
