"""Layered recording (behaviors/layering.py) against a small simulated robot. No robot, no window."""

import math
import unittest

from behaviors.keyboard import Keyboard
from behaviors.layering import Studio, merge, owned, reverse_drive
from behaviors.sequence import Sequence
from behaviors import recording
from executive import Executive
from functions.health import Health
from link.frame import Command

TICK = 0.11
FWD = Command(y=127 + 56)


class Rig:
    """The hub's loop order, with a robot whose arm follows J/K and whose body follows X/Y."""

    def __init__(self, h=82.0, i=40.0):
        self.kb = Keyboard()
        self.executive = Executive(default=self.kb)
        self.studio = Studio(self.executive, self.kb)
        self.t, self.frame, self.h, self.i = 0.0, 0, h, i
        self.pos, self.heading = [0.0, 0.0], 0.0
        self.sent, self.notes = [], []

    def health(self) -> Health:
        return Health(battery="289", heading=int(self.heading) % 360, pitch=0, roll=0,
                      lower_deg=int(round(self.h)), upper_deg=int(round(self.i)), at=self.t, frames=self.frame)

    def note(self, text):
        if text:
            self.notes.append(text)

    def press(self, kind):
        self.note(self.studio.handle(kind, self.t, self.health()))

    def run(self, seconds, keys=frozenset()):
        for _ in range(int(round(seconds / TICK))):
            if round(self.t / TICK) % 3 == 0:
                self.frame += 1
            health = self.health()
            self.kb.observe(frozenset(keys))
            self.note(self.studio.keys(frozenset(keys), self.t, health))
            if self.executive.behavior is not None and self.kb.wants_control():
                self.executive.cancel("key")
            self.note(self.studio.tick(self.t, health))
            cmd = self.executive.command(health, self.t)
            self.studio.after_command(cmd, self.t)
            self.sent.append((self.t, cmd))
            dh = -(cmd.j - 127) / 60 * 14 * TICK                # J below 127 raises h
            self.h += dh
            self.i += (cmd.k - 127) / 60 * 17 * TICK - dh       # i is relative to the lower arm
            self.heading += (cmd.x - 127) / 56 * 40 * TICK
            step = (cmd.y - 127) / 56 * 0.5 * TICK
            self.pos[0] += step * math.sin(math.radians(self.heading))
            self.pos[1] += step * math.cos(math.radians(self.heading))
            self.t += TICK


class HelperTests(unittest.TestCase):
    def test_merge_puts_layers_side_by_side_in_time(self):
        drive = [(2.0, FWD), (1.0, Command(x=183))]
        arm = [(0.5, Command()), (1.5, Command(k=67))]
        merged = merge([(owned(drive), drive), (owned(arm), arm)])
        self.assertEqual(merged, [(0.5, FWD), (1.5, Command(y=183, k=67)), (1.0, Command(x=183))])

    def test_merge_cut_and_pan_tilt_together(self):
        self.assertEqual(owned([(1.0, Command(a=90, pan=True))]), frozenset({"pan", "tilt"}))
        self.assertEqual(merge([(frozenset({"Y"}), [(3.0, FWD)])], until=1.25), [(1.25, FWD)])

    def test_reverse_drive(self):
        steps = [(1.0, FWD), (0.4, Command(k=67)), (2.0, Command(x=183))]
        self.assertEqual(reverse_drive(steps), [(2.0, Command(x=71)), (1.0, Command(y=71))])


class StudioTests(unittest.TestCase):
    def record_layer_1(self, rig):
        rig.press("record")
        rig.run(1.0)                                   # waiting before the first key: trimmed
        rig.run(2.0, {"W"})                            # forward 2 s
        rig.run(1.0, {"D"})                            # turn right 1 s
        rig.run(0.5)
        rig.press("record")                            # Stop rec

    def test_layer_1_is_a_normal_recording(self):
        rig = Rig()
        self.record_layer_1(rig)
        self.assertEqual(rig.studio.mode, "between")
        axes, steps = rig.studio.layers[0]
        self.assertEqual(axes, frozenset({"X", "Y"}))
        self.assertAlmostEqual(sum(s for s, _ in steps), 3.0, delta=0.15)     # 1 s wait trimmed, 0.5 s tail too

    def test_layer_resets_then_overdubs_on_top(self):
        rig = Rig()
        self.record_layer_1(rig)
        moved = (list(rig.pos), rig.heading)
        rig.press("layer")
        self.assertEqual(rig.studio.mode, "resetting")
        rig.run(6.0)
        self.assertEqual(rig.studio.mode, "touchup", rig.notes)
        self.assertLess(math.dist(rig.pos, [0, 0]), 0.1 * math.dist(moved[0], [0, 0]) + 0.05)
        self.assertLess(abs(rig.heading), 5)            # this simulation has no startup delay: exact
        rig.run(1.0, {"RETURN"})                       # Go by key
        self.assertEqual(rig.studio.mode, "countdown")
        rig.run(2.5)
        self.assertEqual(rig.studio.mode, "recording")
        start = rig.t
        rig.run(0.5)
        rig.run(1.5, {"I", "S"})                       # arm up; S (drive) belongs to layer 1: ignored
        rig.run(2.0)
        rig.press("record")
        during = [cmd for t, cmd in rig.sent if start <= t < start + 3.0]
        self.assertTrue(all(cmd.y in (127, 183) for cmd in during))      # layer 1 forward plays, S ignored
        self.assertTrue(any(cmd.y == 183 and cmd.k == 67 for cmd in during))
        self.assertEqual(rig.studio.layers[1][0], frozenset({"K"}))
        rig.press("save")
        steps, start_pose = rig.studio.save_request
        self.assertEqual(start_pose, {"h": 82, "i": 40})
        self.assertTrue(any(c.y == 183 and c.k == 67 for _, c in steps))
        self.assertTrue(any(c.x == 183 for _, c in steps))
        rig.press("saved")
        self.assertEqual(rig.studio.mode, "idle")

    def test_redo_drops_only_the_take_and_puts_the_arm_back(self):
        rig = Rig()
        self.record_layer_1(rig)
        rig.press("layer")
        rig.run(6.0)
        rig.press("go")
        rig.run(3.2)
        rig.run(1.5, {"K"})                            # arm down: i rises
        self.assertGreater(rig.i, 55)
        rig.run(0.3, {"R"})                            # redo
        self.assertEqual(len(rig.studio.layers), 1)    # layer 1 kept
        rig.run(10.0)
        self.assertEqual(rig.studio.mode, "touchup", rig.notes)
        self.assertLessEqual(abs(rig.i - 40), 6)       # closed loop back to the start angle
        self.assertLessEqual(abs(rig.h - 82), 6)

    def test_undo_and_discard(self):
        rig = Rig()
        self.record_layer_1(rig)
        rig.press("undo")
        self.assertEqual(rig.studio.mode, "idle")
        self.record_layer_1(rig)
        rig.press("discard")
        self.assertEqual((rig.studio.mode, rig.studio.layers), ("idle", []))

    def test_override_drops_the_take(self):
        rig = Rig()
        self.record_layer_1(rig)
        rig.press("layer")
        rig.run(6.0)
        rig.press("go")
        rig.run(3.5)
        rig.note(rig.studio.on_override(rig.t))
        self.assertEqual(rig.studio.mode, "between")
        self.assertEqual(len(rig.studio.layers), 1)

    def test_routines_are_refused_while_busy(self):
        rig = Rig()
        rig.press("record")
        self.assertTrue(rig.studio.busy)


class PickALayerTests(unittest.TestCase):
    def two_layers(self):
        rig = Rig()
        StudioTests().record_layer_1(rig)              # drive: W 2 s, D 1 s
        rig.press("layer")
        rig.run(6.0)
        rig.press("go")
        rig.run(3.2)
        rig.run(0.5)
        rig.run(1.5, {"I"})                            # layer 2: upper arm
        rig.run(0.5)
        rig.press("record")
        return rig

    def test_redo_layer_1_keeps_layer_2(self):
        rig = self.two_layers()
        layer_2 = rig.studio.layers[1]
        rig.note(rig.studio.handle("select", rig.t, rig.health(), 0))
        self.assertEqual(rig.studio.target, 0)
        rig.run(0.3, {"R"})                            # R redoes the picked layer
        self.assertEqual(rig.studio.mode, "resetting")
        rig.run(12.0)
        self.assertEqual(rig.studio.mode, "touchup", rig.notes)
        rig.run(0.3, {"RETURN"})
        rig.run(3.2)
        self.assertEqual(rig.studio.mode, "recording")
        self.assertIn("layer 1 again", rig.studio.status(rig.t))
        start = rig.t
        rig.run(2.5, {"A", "I"})                       # new layer 1: turn left; I belongs to layer 2
        rig.press("record")
        during = [c for t, c in rig.sent if start <= t < rig.t]
        self.assertTrue(any(c.k == 67 and c.x < 127 for c in during))   # layer 2 replays under the new 1
        self.assertEqual(rig.studio.layers[1], layer_2)                 # untouched
        self.assertEqual(rig.studio.layers[0][0], frozenset({"X"}))     # replaced: left turn only
        self.assertIsNone(rig.studio.target)
        self.assertEqual(len(rig.studio.layers), 2)

    def test_view_lists_layers_and_the_pick(self):
        rig = self.two_layers()
        rows = rig.studio.view(rig.t)
        self.assertEqual([r[0] for r in rows], [0, 1])
        self.assertIn("drive", rows[0][1])
        self.assertIn("upper arm", rows[1][1])
        rig.studio.handle("select", rig.t, rig.health(), 1)
        self.assertEqual(rig.studio.view(rig.t)[1][2], "picked")
        rig.studio.handle("select", rig.t, rig.health(), 1)            # click again: unpicked
        self.assertIsNone(rig.studio.target)
        rig.studio.handle("select", rig.t, rig.health(), 0)
        rig.press("undo")                                              # deletes the picked one
        self.assertEqual(rig.studio.layers[0][0], frozenset({"K"}))


class PlayTests(unittest.TestCase):
    def test_play_resets_then_plays_every_layer_together(self):
        rig = PickALayerTests().two_layers()
        rig.press("play")
        self.assertEqual(rig.studio.mode, "playing")
        self.assertTrue(rig.studio.busy)
        start = rig.t
        rig.run(20.0)
        self.assertEqual(rig.studio.mode, "between", rig.notes)
        self.assertIn("preview done", rig.notes[-1])
        during = [c for t, c in rig.sent if t >= start]
        self.assertTrue(any(c.y == 71 for c in during))                  # drove back first
        self.assertTrue(any(c.y == 183 and c.k == 67 for c in during))   # then both layers at once
        self.assertEqual(len(rig.studio.layers), 2)                      # nothing changed
        rig.press("layer")                                               # and it can reset after
        rig.run(12.0)
        self.assertEqual(rig.studio.mode, "touchup", rig.notes)

    def test_a_key_stops_the_preview(self):
        rig = PickALayerTests().two_layers()
        rig.press("layer")
        rig.run(12.0)
        rig.press("play")                                                # from touch-up: no reset
        rig.run(0.6)
        rig.run(0.3, {"S"})
        self.assertEqual(rig.studio.mode, "between")
        self.assertIn("preview stopped", rig.notes[-1])
        self.assertTrue(rig.studio.played)                               # what ran, to drive back


class FoldedArmTests(unittest.TestCase):
    """2026-12-04 on the robot: Record with the upper arm folded (i=126); the reset stopped at
    i=107, the dance band's edge, every time, so it looked like it kept the first take's pose."""

    def test_a_new_record_after_discard_takes_the_new_pose(self):
        rig = Rig(h=91, i=135)
        StudioTests().record_layer_1(rig)
        rig.press("discard")
        rig.h, rig.i = 98.0, 126.0
        StudioTests().record_layer_1(rig)
        self.assertEqual(rig.studio.start_pose, {"h": 98, "i": 126})

    def test_reset_goes_back_above_the_dance_band(self):
        rig = Rig(h=98, i=126)
        rig.press("record")
        rig.run(1.5, {"I"})                            # arm moves during layer 1 (i falls)
        rig.press("record")
        self.assertLess(rig.i, 110)
        rig.press("layer")
        rig.run(12.0)
        self.assertEqual(rig.studio.mode, "touchup", rig.notes)
        self.assertLessEqual(abs(rig.i - 126), 6)

    def test_taught_replay_may_start_folded_but_dances_may_not(self):
        from behaviors.dances import Dance
        rig = Rig(h=98, i=126)
        rig.executive.start(recording.replay("fold", [(1.0, Command(k=67))], {"h": 98, "i": 126}),
                            0.0, rig.health())
        rig.run(8.0)
        self.assertIn("done", rig.executive.reason)
        rig = Rig(h=98, i=126)
        rig.executive.start(Dance("wave", start_i=None), 0.0, rig.health())
        rig.run(2.0)
        self.assertIn("left 25..110", rig.executive.reason)


class ReplayStartPoseTests(unittest.TestCase):
    def test_an_arm_recording_goes_to_its_start_pose_first(self):
        steps = [(1.0, Command(k=67))]
        self.assertIsInstance(recording.replay("x", steps, {"h": 82, "i": 60}), Sequence)
        self.assertNotIsInstance(recording.replay("x", [(1.0, FWD)], {"h": 82, "i": 60}), Sequence)
        rig = Rig(h=70, i=90)
        rig.executive.start(recording.replay("wave back", steps, {"h": 82, "i": 60}), 0.0, rig.health())
        rig.run(15.0)
        self.assertIsNone(rig.executive.behavior, rig.executive.reason)
        self.assertIn("done", rig.executive.reason)


if __name__ == "__main__":
    unittest.main()
