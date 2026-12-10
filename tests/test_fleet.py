"""The fleet: several robots, each with its own Executive, driven by simulated robots. No serial port."""

import json
import tempfile
import unittest
from pathlib import Path

from behaviors import ROUTINES
from fleet import Fleet, Robot, load_fleet
from link.frame import PERIOD_S
from link.sim import SimRobot


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class FleetTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.robots = [Robot(name, SimRobot(clock=self.clock)) for name in ("1387", "2445", "1365")]
        self.fleet = Fleet(self.robots, ROUTINES)
        self.i = 0

    def tick(self, seconds: float = PERIOD_S) -> list[str]:
        """Run the fleet loop for this long, as the hub would."""
        notes = []
        end = self.clock.now + seconds
        while self.clock.now < end - 1e-9:
            self.clock.now += PERIOD_S
            notes += self.fleet.step(self.i, self.clock.now, self.clock.now)
            self.i += 1
        return notes

    def running(self) -> dict[str, str]:
        return {r.name: r.executive.in_charge() for r in self.robots}

    def test_sim_telemetry_reaches_each_robot(self):
        self.tick(0.5)
        for robot in self.robots:
            self.assertEqual(robot.state(self.clock.now), "linked")
            self.assertEqual(robot.health.upper_deg, 80)

    def test_run_on_some_robots_only(self):
        self.tick(0.5)
        notes = self.fleet.run("wave", ["1387", "2445"], self.clock.now)
        self.assertEqual(notes, ["1387: run wave", "2445: run wave"])
        self.assertEqual(self.running(), {"1387": "wave", "2445": "wave", "1365": "nothing"})

    def test_two_robots_two_routines_at_once(self):
        self.tick(0.5)
        self.fleet.run("wave", ["1387", "2445"], self.clock.now)
        self.fleet.run("nod", ["1365"], self.clock.now)
        self.assertEqual(self.running(), {"1387": "wave", "2445": "wave", "1365": "nod"})

    def test_the_arm_really_moves_and_the_wave_finishes(self):
        self.tick(0.5)
        self.fleet.run("wave", ["1387"], self.clock.now)
        self.tick(1.5)
        self.assertLess(self.robots[0].health.upper_deg, 80)      # K up: i falls
        self.assertEqual(self.robots[1].health.upper_deg, 80)     # not asked, did not move
        notes = self.tick(6.0)
        self.assertEqual(self.running()["1387"], "nothing")
        self.assertTrue(any(n.startswith("1387: wave done") for n in notes), notes)

    def test_a_tipped_robot_refuses_and_the_others_go(self):
        self.robots[2].port.tip()
        self.tick(0.5)
        notes = self.fleet.run("wave", ["1387", "2445", "1365"], self.clock.now)
        self.assertEqual(notes[:2], ["1387: run wave", "2445: run wave"])
        self.assertIn("tilted", notes[2])
        self.assertEqual(self.running()["1365"], "nothing")
        self.assertFalse(any("tilted" in n for n in self.tick()))     # said once, not again next tick

    def test_stop_only_the_named_robots(self):
        self.tick(0.5)
        self.fleet.run("wave", ["1387", "2445"], self.clock.now)
        self.fleet.stop(["1387"])
        self.assertEqual(self.running(), {"1387": "nothing", "2445": "wave", "1365": "nothing"})

    def test_ocu_override_on_one_robot_cancels_only_its_routine(self):
        self.tick(0.5)
        self.fleet.run("wave", ["1387", "2445"], self.clock.now)
        self.robots[0].port.read = lambda: b"\r\n# OCU OVERRIDE\r\n"
        notes = self.tick()
        self.assertIn("1387: OCU override: routine cancelled, laptop waits", notes)
        self.assertEqual(self.running(), {"1387": "OCU", "2445": "wave", "1365": "nothing"})

    def test_robots_wait_for_each_other_then_dance_together(self):
        self.robots[1].port.upper = 40          # 2445 far from the start pose: its arm moves up first
        self.tick(0.5)
        self.fleet.run("wave", ["1387", "2445"], self.clock.now)
        dances = {r.name: r.executive.behavior for r in self.robots[:2]}
        self.tick(1.0)
        self.assertIsNone(dances["1387"].t0)    # in position, holding at rest
        self.assertIn("waiting for the other robots", dances["1387"].reason)
        self.assertEqual(self.robots[0].health.upper_deg, 80)
        notes = self.tick(20.0)
        self.assertIn("1387: in position, starting together", notes)
        self.assertIn("2445: in position, starting together", notes)
        self.assertIsNotNone(dances["1387"].t0)
        self.assertEqual(dances["1387"].t0, dances["2445"].t0)     # the same tick
        self.assertEqual(self.running()["1387"], "nothing")         # both finished

    def test_a_stopped_robot_is_not_waited_for(self):
        self.robots[1].port.upper = 40
        self.tick(0.5)
        self.fleet.run("wave", ["1387", "2445"], self.clock.now)
        wave = self.robots[0].executive.behavior
        self.tick(0.5)
        self.fleet.stop(["2445"])
        self.tick(0.5)
        self.assertIsNotNone(wave.t0)

    def test_one_robot_does_not_wait(self):
        self.tick(0.5)
        self.fleet.run("wave", ["1387"], self.clock.now)
        self.tick(0.3)
        self.assertIsNotNone(self.robots[0].executive.behavior.t0)

    def test_each_robot_its_own_dance_starting_together(self):
        self.tick(0.5)
        notes = self.fleet.run_each({"1387": "wave", "2445": "nod", "1365": "salute"}, self.clock.now)
        self.assertEqual(notes, ["1387: run wave", "2445: run nod", "1365: run salute"])
        dances = {r.name: r.executive.behavior for r in self.robots}
        self.tick(0.5)
        self.assertEqual(len({d.t0 for d in dances.values()}), 1)        # the same tick

    def test_a_goal_routine_is_not_waited_for(self):
        self.tick(0.5)
        self.fleet.run_each({"1387": "wave", "2445": "upper arm to i=40"}, self.clock.now)
        self.tick(0.5)
        self.assertIsNotNone(self.robots[0].executive.behavior.t0)

    def test_get_ready_holds_until_start(self):
        self.robots[1].port.upper = 40          # 2445 has to move its arm first
        self.tick(0.5)
        self.fleet.run_each({"1387": "wave", "2445": "nod"}, self.clock.now, hold=True)
        dances = {r.name: r.executive.behavior for r in self.robots[:2]}
        self.assertEqual(self.fleet.readiness(), (0, 2))
        self.tick(0.5)
        self.assertEqual(self.fleet.readiness(), (1, 2))      # 1387 in position, 2445 moving
        self.tick(20.0)
        self.assertEqual(self.fleet.readiness(), (2, 2))      # all in position: the hub shows Start
        self.assertIsNone(dances["1387"].t0)                  # and nobody has started
        self.assertIn("waiting for Start", dances["1387"].reason)
        self.assertEqual(self.fleet.go(), ["Start"])
        notes = self.tick()
        self.assertIn("1387: in position, starting together", notes)
        self.assertEqual(dances["1387"].t0, dances["2445"].t0)
        self.assertIsNone(self.fleet.readiness())             # back to Get ready

    def test_get_ready_holds_a_single_robot_too(self):
        self.tick(0.5)
        self.fleet.run("wave", ["1387"], self.clock.now, hold=True)
        self.tick(2.0)
        self.assertIsNone(self.robots[0].executive.behavior.t0)
        self.assertEqual(self.fleet.readiness(), (1, 1))
        self.fleet.go()
        self.tick()
        self.assertIsNotNone(self.robots[0].executive.behavior.t0)

    def test_stopping_everyone_while_held_ends_the_hold(self):
        self.tick(0.5)
        self.fleet.run("wave", ["1387", "2445"], self.clock.now, hold=True)
        self.tick(1.0)
        self.fleet.stop(["1387", "2445"])
        self.tick()
        self.assertIsNone(self.fleet.readiness())
        self.assertEqual(self.fleet.gates, [])

    def test_a_goal_routine_does_not_hold(self):
        self.tick(0.5)
        self.fleet.run("upper arm to i=40", ["1387"], self.clock.now, hold=True)
        self.assertIsNone(self.fleet.readiness())

    def test_no_telemetry_is_not_linked(self):
        silent = Robot("9999", SimRobot(clock=self.clock))
        silent.port.read = lambda: b""
        self.assertEqual(silent.state(0.0), "no telemetry (not linked?)")


class FleetFileTests(unittest.TestCase):
    def test_names_and_ports_in_file_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "fleet.json"
            path.write_text(json.dumps({"1387": "COM6", "2445": "COM7", "1365": "sim"}))
            self.assertEqual(list(load_fleet(path).items()),
                             [("1387", "COM6"), ("2445", "COM7"), ("1365", "sim")])

    def test_the_repo_fleet_file_loads(self):
        self.assertIn("1387", load_fleet())


if __name__ == "__main__":
    unittest.main()
