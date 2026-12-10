"""Teach by demonstration: the recorder, save / load, and replaying a recording. No robot."""

import json
import tempfile
import unittest
from pathlib import Path

from behaviors import recording
from executive import Executive
from functions.health import Health
from link.frame import Command

TURN = Command(x=127 + 56)       # turn right at drive speed 3
TICK = 0.11


def healthy(now: float, upper: int = 80) -> Health:
    return Health(battery="289", heading=90, pitch=0, roll=0, lower_deg=52, upper_deg=upper,
                  at=now, frames=int(now * 10))


def record(sequence) -> list:
    """sequence: (ticks, Command) pairs, fed one tick at a time like the hub does."""
    r = recording.Recorder()
    r.start(0.0)
    t = 0.0
    for ticks, cmd in sequence:
        for _ in range(ticks):
            r.add(cmd, t)
            t += TICK
    return r.stop(t)


class RecorderTests(unittest.TestCase):
    def test_trims_rest_before_and_after_and_merges_ticks(self):
        steps = record([(10, Command()), (30, TURN), (5, Command()), (8, Command(x=127 - 56)), (20, Command())])
        self.assertEqual([cmd for _, cmd in steps], [TURN, Command(), Command(x=71)])
        self.assertAlmostEqual(steps[0][0], 30 * TICK, places=2)
        self.assertAlmostEqual(steps[1][0], 5 * TICK, places=2)    # a pause in the middle is kept
        self.assertAlmostEqual(steps[2][0], 8 * TICK, places=2)

    def test_nothing_moved_gives_no_steps(self):
        self.assertEqual(record([(20, Command())]), [])

    def test_not_recording_ignores_commands(self):
        r = recording.Recorder()
        r.add(TURN, 0.0)
        self.assertEqual(r.stop(1.0), [])


class SaveLoadTests(unittest.TestCase):
    def test_round_trip_keeps_only_changed_fields(self):
        steps = record([(30, TURN), (5, Command()), (10, Command(k=67, grip=1))])
        with tempfile.TemporaryDirectory() as d:
            path = recording.save("Turn Around!", steps, Path(d))
            self.assertEqual(path.name, "turn-around.json")
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data["steps"][0], {"s": steps[0][0], "x": 183})
            name, loaded, start = recording.load(path)
            self.assertEqual(name, "Turn Around!")
            self.assertEqual(loaded, steps)
            self.assertEqual(start, {})
            self.assertEqual(recording.load_all(Path(d)), {"Turn Around!": (steps, {})})
            recording.save("arm", steps, Path(d), start={"h": 82, "i": 40}, layers=2)
            self.assertEqual(recording.load(Path(d) / "arm.json")[2], {"h": 82, "i": 40})

    def test_a_broken_file_is_skipped(self):
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "bad.json").write_text("{not json", encoding="utf-8")
            recording.save("ok", [(1.0, TURN)], Path(d))
            self.assertEqual(list(recording.load_all(Path(d))), ["ok"])


class ReplayTests(unittest.TestCase):
    def run_replay(self, steps, upper: int = 80):
        behavior = recording.replay("turn around", steps)
        executive = Executive()
        self.assertTrue(executive.start(behavior, 0.0, healthy(0.0, upper)), executive.reason)
        sent, t = [], 0.0
        while executive.behavior is not None and t < 30:
            sent.append(executive.command(healthy(t, upper), t))
            t += TICK
        return behavior, sent

    def test_replays_the_recorded_commands_for_the_recorded_time(self):
        steps = record([(30, TURN), (5, Command()), (10, Command(x=71))])
        behavior, sent = self.run_replay(steps)
        self.assertEqual(behavior.status, "done", behavior.reason)
        self.assertEqual(behavior.name, "taught: turn around")
        self.assertAlmostEqual(sum(c == TURN for c in sent), 30, delta=1)
        self.assertAlmostEqual(sum(c == Command(x=71) for c in sent), 10, delta=1)

    def test_a_drive_only_recording_ignores_the_arm(self):
        # The arm far outside its dance band (i=18, as on 2026-12-04) must not block a spin.
        behavior, sent = self.run_replay([(1.0, TURN)], upper=18)
        self.assertEqual(behavior.status, "done", behavior.reason)
        self.assertNotIn("i", behavior.needs_telemetry)
        self.assertTrue(all(c.k == 127 for c in sent))

    def test_an_arm_recording_uses_the_sensor_range_and_no_dance_start_pose(self):
        # It repeats what the operator did by hand, so the dances' 25..110 band does not apply.
        behavior, sent = self.run_replay([(1.0, Command(k=67))], upper=130)
        self.assertEqual(behavior.status, "done", behavior.reason)
        behavior, sent = self.run_replay([(1.0, Command(k=67))], upper=50)
        self.assertEqual(behavior.status, "done", behavior.reason)
        self.assertEqual(sent[0].k, 67)            # straight in: no move to i=80 first


class ReplayBandTests(unittest.TestCase):
    def test_a_raised_arm_below_zero_is_allowed_but_a_fold_stops(self):
        """2026-12-09: a taught spin raised the arm to i=-7 and a 0 limit cut it off."""
        steps = [(1.0, Command(x=183, k=37))]           # turning, arm up
        for upper, status in ((-7, "done"), (145, "failed")):
            behavior = recording.replay("spin", steps)
            behavior.start(0.0)
            t = 0.0
            while behavior.status == "running" and t < 3.0:
                behavior.tick(healthy(t, upper=upper), t)
                t += TICK
            self.assertEqual(behavior.status, status, upper)


    def test_a_start_pose_past_the_fold_limit_starts_just_below_it(self):
        from behaviors.dances import FOLD_LIMIT
        seq = recording.replay("folded", [(1.0, Command(k=37))], {"h": 90, "i": 145})
        self.assertEqual(seq.parts[-2].target, FOLD_LIMIT - recording.START_MARGIN)

if __name__ == "__main__":
    unittest.main()
