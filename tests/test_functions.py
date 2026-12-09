"""Functions (attitude, compass), the tilt guard, and the closed-loop behaviors. No robot.

ArmTo and FaceHeading are run against small simulations: telemetry every 0.3 s, ticks every
0.11 s, motion rates measured from the robot's own logs.
"""

import unittest

from behaviors import ROUTINES
from behaviors.arm_to import ArmTo
from behaviors.dances import Dance
from behaviors.face_heading import FaceHeading
from behaviors.keyboard import Keyboard
from executive import Executive
from functions.attitude import TILT_LIMIT_DEG, describe, tilt_problem
from functions.compass import Compass, heading_error
from functions.health import Health
from link.frame import Command


def healthy(now: float, upper: int = 80, heading: int = 90, pitch: int = 0, roll: int = 0,
            frame: int | None = None, lower: int = 76) -> Health:
    return Health(battery="289", heading=heading, pitch=pitch, roll=roll, lower_deg=lower, upper_deg=upper,
                  at=now, frames=int(now * 10) if frame is None else frame)


class AttitudeTests(unittest.TestCase):
    def test_tilt_problem(self):
        self.assertEqual(tilt_problem(healthy(0, pitch=3, roll=-2)), "")
        self.assertIn(f"roll -{TILT_LIMIT_DEG + 1}", tilt_problem(healthy(0, roll=-(TILT_LIMIT_DEG + 1))))
        self.assertEqual(tilt_problem(Health()), "")          # no reading yet: no veto
        self.assertTrue(describe(healthy(0, pitch=18)).startswith("TILTED"))
        self.assertTrue(describe(healthy(0)).startswith("level"))


class CompassTests(unittest.TestCase):
    def test_heading_error_takes_the_short_way(self):
        self.assertEqual(heading_error(0, 350), 10)           # right 10, not left 350
        self.assertEqual(heading_error(0, 10), -10)
        self.assertEqual(abs(heading_error(90, 270)), 180)   # exactly opposite: either way

    def test_steady_only_after_rest_and_no_change(self):
        c = Compass()
        c.reset(0.0)
        for n, h in enumerate((357, 357, 357, 357, 325, 325, 326, 325, 325, 326, 325)):
            c.update(healthy(n * 0.33, heading=h, frame=n), n * 0.33)   # the 12-04 stop at 88.2 s
            if n == 3:
                self.assertFalse(c.steady(n * 0.33))          # 357 looks steady, but too soon
        self.assertFalse(c.steady(3.3))                       # 325 since 1.32 s: not yet 2 s
        self.assertTrue(c.steady(3.5))
        self.assertEqual(c.heading(), 325)

    def test_mean_across_north_and_new_frames_only(self):
        c = Compass()
        c.reset(0.0)
        for n, h in enumerate((358, 2, 0, 359, 1, 0, 2, 358, 0, 1)):
            c.update(healthy(n * 0.4, heading=h, frame=n), n * 0.4)
        c.update(healthy(3.7, heading=180, frame=9), 3.7)     # same frame again: ignored
        self.assertTrue(c.steady(3.7))
        self.assertEqual(c.heading(), 0)


class GuardTests(unittest.TestCase):
    def test_tilt_refuses_a_routine_and_stops_a_running_one(self):
        executive = Executive(default=Keyboard())
        self.assertFalse(executive.start(Dance("wave"), 0.0, healthy(0, roll=20)))
        self.assertIn("tilted", executive.reason)
        self.assertTrue(executive.start(Dance("wave"), 0.0, healthy(0)))
        self.assertEqual(executive.command(healthy(0.0), 0.0).k, 67)
        self.assertEqual(executive.command(healthy(0.5, pitch=-18), 0.5).k, 67)   # one frame: not yet
        self.assertEqual(executive.command(healthy(0.6, pitch=-18), 0.6), Command())
        self.assertIsNone(executive.behavior)
        self.assertIn("wave stopped: tilted", executive.reason)

    def test_one_tilted_frame_does_not_stop_a_routine(self):
        # 2026-12-04: one pitch +20 frame right after a fast spin; the robot had not rocked.
        executive = Executive(default=Keyboard())
        self.assertTrue(executive.start(Dance("wave"), 0.0, healthy(0)))
        for t, pitch in ((0.1, 0), (0.2, 20), (0.3, -1), (0.4, 0), (0.5, 22), (0.6, 0)):
            self.assertEqual(executive.command(healthy(t, pitch=pitch), t).k, 67, f"t={t}")
        self.assertIsNotNone(executive.behavior)

    def test_the_same_frame_twice_is_still_one_frame(self):
        executive = Executive(default=Keyboard())
        self.assertTrue(executive.start(Dance("wave"), 0.0, healthy(0)))
        for t in (0.20, 0.21, 0.22):                           # three ticks, one telemetry frame
            self.assertEqual(executive.command(healthy(t, pitch=20, frame=2), t).k, 67)
        self.assertIsNotNone(executive.behavior)

    def test_tilt_never_stops_the_keys(self):
        kb = Keyboard()
        executive = Executive(default=kb)
        kb.observe(frozenset({"K"}))
        self.assertEqual(executive.command(healthy(0, roll=25), 0.0).k, 187)


class ArmToTests(unittest.TestCase):
    """Simulated upper arm: i moves 17 deg/s at K +/-60 (2026-12-02 logs)."""

    def run_arm(self, start_i: float, target: int, rate: float = 17.0, seconds: float = 20.0):
        arm = ArmTo(target)
        executive = Executive()
        self.assertTrue(executive.start(arm, 0.0))
        i, t, frame, last = start_i, 0.0, 0, 0.0
        reading = healthy(0.0, upper=int(start_i), frame=0)
        while t < seconds and executive.behavior is not None:
            if t - last >= 0.3:
                frame, last = frame + 1, t
                reading = healthy(t, upper=int(round(i)), frame=frame)
            cmd = executive.command(reading, t)
            i += (cmd.k - 127) / 60 * rate * 0.11            # K above 127 raises i
            t += 0.11
        return arm, i

    def test_reaches_a_higher_target(self):
        arm, i = self.run_arm(40, 90)
        self.assertEqual(arm.status, "done", arm.reason)
        self.assertLessEqual(abs(i - 90), 6)

    def test_reaches_a_lower_target(self):
        arm, i = self.run_arm(100, 40)
        self.assertEqual(arm.status, "done", arm.reason)
        self.assertLessEqual(abs(i - 40), 6)

    def test_already_there(self):
        arm, _ = self.run_arm(88, 90)
        self.assertEqual(arm.status, "done", arm.reason)

    def test_stall_is_reported(self):
        arm, _ = self.run_arm(40, 90, rate=0.0)
        self.assertEqual(arm.status, "failed")
        self.assertIn("not moving", arm.reason)

    def test_target_outside_the_safe_band_is_refused(self):
        with self.assertRaises(ValueError):
            ArmTo(118)


class DanceStartTests(unittest.TestCase):
    """Dances move to their start pose first (2026-12-04: salute from i=40 hit the band floor)."""

    def run_dance(self, name: str, start_i: float, rate: float = 17.0, start_h: float = 76):
        dance = Dance(name)
        executive = Executive()
        self.assertTrue(executive.start(dance, 0.0))
        h, i, t, frame, last, danced_low = start_h, start_i, 0.0, 0, 0.0, 999.0
        reading = healthy(0.0, upper=int(start_i), lower=int(start_h), frame=0)
        while t < 60 and executive.behavior is not None:
            if t - last >= 0.3:
                frame, last = frame + 1, t
                reading = healthy(t, upper=int(round(i)), lower=int(round(h)), frame=frame)
            cmd = executive.command(reading, t)
            dh = (127 - cmd.j) / 60 * 14.0 * 0.11      # J below 127 raises h
            h += dh
            i += (cmd.k - 127) / 60 * rate * 0.11 - dh  # i is relative to the lower arm
            if dance.t0 is not None and not hasattr(dance, "h_at_start"):
                dance.h_at_start, dance.i_at_start = h, i
            if dance.t0 is not None:
                danced_low = min(danced_low, i)
            t += 0.11
        return dance, danced_low

    def test_every_dance_from_a_low_or_out_of_band_start(self):
        for name in ("wave", "nod", "salute"):
            for start in (40, 18, 105):
                dance, low = self.run_dance(name, start)
                self.assertEqual(dance.status, "done", f"{name} from i={start}: {dance.reason}")
                self.assertGreater(low, 25, f"{name} from i={start}")

    def test_the_lower_arm_goes_to_its_start_angle_too(self):
        for start_h in (52, 105):
            dance, _ = self.run_dance("wave", 80, start_h=start_h)
            self.assertEqual(dance.status, "done", dance.reason)
            self.assertLessEqual(abs(dance.h_at_start - 76), 6, f"from h={start_h}")
            self.assertLessEqual(abs(dance.i_at_start - 80), 6, f"from h={start_h}")


class FaceHeadingTests(unittest.TestCase):
    def test_runnable_now_that_turning_is_proven(self):
        self.assertEqual(Executive.check(ROUTINES["face north"]()), "")
        self.assertEqual(Executive.check(ROUTINES["turn around"]()), "")
        self.assertEqual(Executive.check(ROUTINES["upper arm to i=40"]()), "")

    def simulate(self, face: FaceHeading, start: float, right_rate: float = 50.0, left_rate: float = 25.0,
                 lag: float = 1.8, skew: int = 8, dead: float = 0.8):
        """The robot as the 2026-12-04 log shows it.

        Turns at right_rate / left_rate deg/s at X 127+/-43, after `dead` s of not moving at each start.
        The compass takes a new value once a second, showing the heading from `lag` s earlier (plus
        `skew` if the motors were running then); telemetry frames every 0.3 s repeat it.
        """
        face.start(0.0)
        heading, t, frame, last, right = start, 0.0, 0, -1.0, False
        history = [(0.0, start, False)]               # (time, true heading, turning)
        shown, next_sample, moving_since = start, 0.0, None
        while t < 120 and face.status == "running":
            if t >= next_sample:
                then = [h for h in history if h[0] <= t - lag] or history[:1]
                shown = (then[-1][1] + (skew if then[-1][2] else 0)) % 360
                next_sample += 1.0
            if t - last >= 0.3:
                frame, last = frame + 1, t
            cmd = face.tick(healthy(t, heading=int(round(shown)) % 360, frame=frame), t)
            turning = cmd.x != 127
            right |= cmd.x > 127
            moving_since = (moving_since if moving_since is not None else t) if turning else None
            if turning and t - moving_since >= dead:
                heading = (heading + (right_rate if cmd.x > 127 else -left_rate) * 0.11) % 360
            history.append((t, heading, turning))
            t += 0.11
        return heading, right

    def test_the_12_04_run_face_north_from_313(self):
        face = FaceHeading(target=0, name="face north")
        heading, right = self.simulate(face, 313)
        self.assertEqual(face.status, "done", face.reason)
        self.assertLessEqual(abs(heading_error(0, heading)), 10)

    def test_robust_to_turn_rate_lag_and_skew(self):
        fails, n = [], 0
        for right_rate, left_rate in ((50, 25), (25, 50), (15, 15), (45, 45), (70, 60)):
            for lag, dead in ((1.0, 0.2), (2.0, 0.8), (1.8, 1.0)):
                for skew in (-12, 0, 12):
                    for start in (5, 40, 181, 313):
                        face = FaceHeading(target=0, name="face north")
                        h, _ = self.simulate(face, start, right_rate, left_rate, lag, skew, dead)
                        n += 1
                        if face.status != "done" or abs(heading_error(0, h)) > 12:
                            fails.append((right_rate, left_rate, lag, skew, start, face.status, round(h)))
        self.assertLessEqual(len(fails), n // 50, fails[:5])

    def test_turns_the_short_way_and_settles(self):
        face = FaceHeading(target=0, name="face north")
        heading, right = self.simulate(face, 300)
        self.assertEqual(face.status, "done", face.reason)
        self.assertTrue(right)                                 # 300 -> 0 is 60 right, not 300 left
        self.assertLessEqual(abs(heading_error(0, heading)), 10)

    def test_turn_around_is_relative_to_where_it_started(self):
        face = FaceHeading(turn_by=180, name="turn around")
        heading, _ = self.simulate(face, 45)
        self.assertEqual(face.status, "done", face.reason)
        self.assertLessEqual(abs(heading_error(225, heading)), 10)


if __name__ == "__main__":
    unittest.main()
