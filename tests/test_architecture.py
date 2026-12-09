"""Packet bytes, frames, keyboard, dances, the hub rules and the OCU cancel. No robot, no serial port."""

import unittest

from behaviors.keyboard import Keyboard
from behaviors import ROUTINES
from behaviors.dances import I_MAX, Dance
from link.packet import arm_payload, build_cycle, split_packets
from executive import Executive
from link.frame import PROVEN_AXES, Command, build_radio_frame
from link.robot import RadioLink
from functions.health import Health

# Cycles captured from the OCU on 2026-12-04 (mid drive dial). build_cycle must reproduce them
# byte for byte, CRCs included. The log files themselves stay gitignored.
# Rest, logs/sniff_20261204_132053_radio-drive-fwd.log, counter 0x1321.
CAPTURED_REST = bytes.fromhex(
    "2A1A0B010504012102020120010106001321210080FF80FF1F20"
    "2A190B0101060131020201200101050013220280FF80FF4BF9"
    "2A440B019404010702020120010130001323"
    "5530303158313237593132374A3132374B313237413132374231323743303844303145303030303446304C3132370D0A"
    "BF10"
)
# Driving back, X122 Y071: logs/sniff_20261204_131905_radio-drive-fwd-back.log, counter 0x0678.
CAPTURED_DRIVE_BACK = bytes.fromhex(
    "2A1A0B01050401210202012001010600067821007BFA48C7E975"
    "2A190B0101060131020201200101050006790280FF80FFB613"
    "2A440B01940401070202012001013000067A"
    "5530303158313232593037314A3132374B313237413132374231323743303844303145303030303446304C3132370D0A"
    "3C5C"
)


def healthy(now: float, upper: int = 80, heading: int = 90, pitch: int = 0, roll: int = 0,
            frame: int | None = None) -> Health:
    """A fresh, active reading. frame defaults to a new frame number per call time."""
    return Health(battery="289", heading=heading, pitch=pitch, roll=roll, lower_deg=76, upper_deg=upper,
                  at=now, frames=int(now * 10) if frame is None else frame)


class PacketTests(unittest.TestCase):
    def test_captured_rest_cycle_matches_byte_for_byte(self):
        cycle, counter = build_cycle(0x1321, build_radio_frame(e=4))
        self.assertEqual(cycle, CAPTURED_REST)
        self.assertEqual(counter, 0x1321 + 3)
        self.assertEqual(split_packets(CAPTURED_REST), [
            CAPTURED_REST[:26],
            CAPTURED_REST[26:26 + 25],
            CAPTURED_REST[26 + 25:],
        ])

    def test_captured_drive_cycle_matches_byte_for_byte(self):
        # The first packet carries X and Y again; the laptop used to send it at rest always.
        cycle, _ = build_cycle(0x0678, build_radio_frame(Command(x=122, y=71), e=4))
        self.assertEqual(cycle, CAPTURED_DRIVE_BACK)

    def test_arm_packet_tracks_k(self):
        frame = build_radio_frame(Command(k=67), e=4100)
        self.assertEqual(frame, b"U001X127Y127J127K067A127B127C08D01E04100F0L127\r\n")
        cycle, _ = build_cycle(0, frame)
        packets = split_packets(cycle)
        self.assertEqual(len(packets), 3)
        self.assertIn(b"K067", packets[2])
        self.assertIn(arm_payload(127, 67), packets[1])

    def test_radio_link_writes_that_cycle(self):
        written = []
        link = RadioLink(written.append)
        link.write_cycle(Command(k=67), 0, 0.0, boot=False)
        packets = split_packets(written[0])
        self.assertEqual(len(packets), 3)
        self.assertIn(b"K067", packets[2])
        self.assertEqual(link.counter, 3)


class HealthAndOverrideTests(unittest.TestCase):
    def test_telemetry_and_override_line(self):
        link = RadioLink(lambda blob: None)
        frame = b"$2001a0b00007c00000d289e132f000g006h052i0119j000\r\n"
        self.assertEqual(link.feed(frame, now=10.0), [])
        self.assertEqual(link.health.upper_deg, 119)
        self.assertEqual(link.health.lower_deg, 52)
        self.assertTrue(link.health.active(10.0))
        self.assertEqual(link.feed(b"\r\n# OCU OVERRIDE\r\n", now=10.2), ["override"])
        self.assertEqual(link.feed(b"more", now=10.3), [])
        self.assertEqual(link.feed(b"\r\n# OCU RELEASED (laptop may drive again)\r\n", now=12.0), ["released"])

    def test_negative_elbow_angle(self):
        link = RadioLink(lambda blob: None)
        link.feed(b"$2001a0b00007c00000d289e010f-19g006h040i-035j000\r\n", now=1.0)
        self.assertEqual(link.health.upper_deg, -35)
        self.assertEqual((link.health.pitch, link.health.roll), (-19, 6))
        self.assertTrue(link.health.active(1.0))
        link.feed(b"$2001a0b00007c00000d000e010f000g000h040i010j000\r\n", now=2.0)
        self.assertFalse(link.health.active(2.0))

    def test_header_2000_from_robot_2445(self):
        link = RadioLink(lambda blob: None)
        link.feed(b"$2000a0b00000c00000d300e238f-01g000h076i0089j00007928k00\r\n", now=1.0)
        self.assertEqual((link.health.battery, link.health.heading, link.health.upper_deg), ("300", 238, 89))
        self.assertTrue(link.health.active(1.0))


class BehaviorTests(unittest.TestCase):
    def test_wave_up_then_down_then_done(self):
        wave = Dance("wave")
        executive = Executive()
        self.assertTrue(executive.start(wave, 0.0))
        waiting = Health()
        self.assertEqual(executive.command(waiting, 1.0), Command())
        self.assertEqual(wave.status, "running")
        self.assertIsNone(wave.t0)

        health = healthy(0.0)
        self.assertEqual(executive.command(health, 0.0).k, 67)
        self.assertEqual(executive.command(healthy(2.4), 2.4).k, 67)
        self.assertEqual(executive.command(healthy(2.5), 2.5).k, 187)
        self.assertEqual(executive.command(healthy(4.9), 4.9).k, 187)
        done = executive.command(healthy(5.0), 5.0)
        self.assertEqual(done, Command())
        self.assertEqual(wave.status, "done")
        self.assertIsNone(executive.behavior)

    def test_dance_stops_when_the_angle_leaves_the_band(self):
        wave = Dance("wave")
        executive = Executive()
        executive.start(wave, 0.0)
        self.assertEqual(executive.command(healthy(0.0, upper=80), 0.0).k, 67)
        stopped = executive.command(healthy(1.0, upper=I_MAX + 1), 1.0)
        self.assertEqual(stopped, Command())
        self.assertEqual(wave.status, "failed")
        self.assertIn(str(I_MAX + 1), wave.reason)
        self.assertEqual(executive.command(healthy(1.2, upper=80), 1.2), Command())

    def test_override_cancels_and_release_does_not_resume(self):
        wave = Dance("wave")
        executive = Executive()
        executive.start(wave, 0.0)
        self.assertEqual(executive.command(healthy(0.0), 0.0).k, 67)
        executive.on_override()
        self.assertEqual(wave.status, "cancelled")
        self.assertFalse(executive.start(Dance("wave"), 0.2))   # locked out until release
        self.assertEqual(executive.command(healthy(0.5), 0.5), Command())
        executive.clear_override()
        self.assertIsNone(executive.behavior)
        self.assertEqual(executive.command(healthy(1.0), 1.0), Command())
        self.assertFalse(executive.ocu_override)

    def test_plain_cancel_does_not_lock_out(self):
        executive = Executive()
        executive.start(Dance("wave"), 0.0)
        executive.cancel("Stop button")
        self.assertIsNone(executive.behavior)
        self.assertFalse(executive.ocu_override)
        self.assertTrue(executive.start(Dance("wave"), 0.1))

    def test_keys_rest_until_the_robot_is_active(self):
        keyboard = Keyboard()
        executive = Executive(default=keyboard)
        keyboard.observe(frozenset({"I"}))
        self.assertEqual(executive.command(Health(), 1.0), Command())
        self.assertEqual(executive.command(healthy(1.0), 1.0).k, 67)
        keyboard.observe(frozenset())
        self.assertEqual(executive.command(healthy(1.5), 1.5), Command())

    def test_arm_max_hold(self):
        keyboard = Keyboard()
        executive = Executive(default=keyboard)
        keyboard.observe(frozenset({"I"}))
        self.assertEqual(executive.command(healthy(0.0), 0.0).k, 67)
        self.assertEqual(executive.command(healthy(6.0), 6.0).k, 67)     # a full sweep: still moving
        self.assertEqual(executive.command(healthy(10.1), 10.1), Command())
        self.assertIn("K", keyboard.locked)
        keyboard.observe(frozenset())
        executive.command(healthy(10.2), 10.2)
        keyboard.observe(frozenset({"I"}))
        self.assertEqual(executive.command(healthy(10.3), 10.3).k, 67)


class HubTests(unittest.TestCase):
    """The executive the way the hub runs it: arrow keys by default, one routine at a time."""

    def setUp(self):
        self.kb = Keyboard()
        self.executive = Executive(default=self.kb)

    def press(self, *keys):
        self.kb.observe(frozenset(keys))

    def test_keys_drive_when_nothing_runs(self):
        self.assertEqual(self.executive.in_charge(), "keys")
        self.press("K")
        self.assertEqual(self.executive.command(healthy(0.0), 0.0).k, 187)

    def test_dance_runs_once_then_keys_again(self):
        self.assertTrue(self.executive.start(Dance("nod"), 0.0))
        self.assertEqual(self.executive.in_charge(), "nod")
        self.assertEqual(self.executive.command(healthy(0.0), 0.0).k, 67)
        self.assertEqual(self.executive.command(healthy(0.7), 0.7).k, 187)
        self.assertEqual(self.executive.command(healthy(4.8), 4.8), Command())   # finished
        self.assertIn("nod done", self.executive.reason)
        self.press("I")
        self.assertEqual(self.executive.command(healthy(5.0), 5.0).k, 67)       # keys again

    def test_arrow_key_cancels_the_dance_and_drives_the_same_tick(self):
        self.executive.start(Dance("wave"), 0.0)
        self.executive.command(healthy(0.0), 0.0)
        self.press("K")
        self.assertTrue(self.kb.wants_control())
        self.executive.cancel("key K")           # what the hub loop does when a control key is down
        self.assertEqual(self.executive.command(healthy(0.1), 0.1).k, 187)
        self.assertIn("wave cancelled: key K", self.executive.reason)

    def test_only_one_routine_at_a_time(self):
        self.assertTrue(self.executive.start(Dance("wave"), 0.0))
        self.assertFalse(self.executive.start(Dance("nod"), 0.1))
        self.assertIn("wave is running", self.executive.reason)
        self.assertEqual(self.executive.in_charge(), "wave")

    def test_override_rests_even_with_keys_held_until_release(self):
        self.press("I")
        self.executive.on_override()
        self.kb.require_release("OCU override")
        self.assertEqual(self.executive.command(healthy(0.0), 0.0), Command())
        self.executive.clear_override()
        self.assertEqual(self.executive.command(healthy(0.1), 0.1), Command())   # still held
        self.press()
        self.executive.command(healthy(0.2), 0.2)
        self.press("I")
        self.assertEqual(self.executive.command(healthy(0.3), 0.3).k, 67)

    def test_every_routine_in_the_menu_is_runnable(self):
        why = {name: Executive.check(make()) for name, make in ROUTINES.items()}
        self.assertEqual(set(why.values()), {""}, why)

    def test_every_dance_uses_only_proven_axes(self):
        from behaviors.dances import DANCES
        for name in DANCES:
            self.assertEqual(Dance(name).needs_axes, frozenset({"J", "K"}), name)   # J: start pose
            self.assertLessEqual(Dance(name).needs_axes, PROVEN_AXES, name)


class KeyboardTests(unittest.TestCase):
    """Every control on the keyboard; only proven ones reach the radio."""

    def setUp(self):
        self.kb = Keyboard()

    def cmd(self, *keys, now=0.0):
        self.kb.observe(frozenset(keys))
        return self.kb.tick(healthy(now), now)

    def test_every_control_maps_to_its_field(self):
        self.assertEqual(self.cmd("W").y, 127 + 56)
        self.assertEqual(self.cmd("S").y, 127 - 56)
        self.assertEqual(self.cmd("D").x, 127 + 56)
        self.assertEqual(self.cmd("A").x, 127 - 56)
        self.assertEqual(self.cmd("U").j, 127 - 60)        # lower arm up: 1 = up
        self.assertEqual(self.cmd("J").j, 127 + 60)
        self.assertEqual(self.cmd("I").k, 127 - 60)
        self.assertEqual(self.cmd("K").k, 127 + 60)
        self.assertEqual(self.cmd("O").b, 127 + 68)
        self.assertEqual(self.cmd("L").b, 127 - 68)
        self.assertEqual(self.cmd("P").grip, 1)
        self.assertEqual(self.cmd(";").grip, -1)
        pan = self.cmd("RIGHT")
        self.assertEqual((pan.a, pan.pan), (127 + 68, True))
        tilt = self.cmd("DOWN")
        self.assertEqual((tilt.a, tilt.pan), (127 - 68, False))

    def test_drive_and_arm_together(self):
        both = self.cmd("W", "A", "I")
        self.assertEqual((both.y, both.x, both.k), (183, 71, 67))

    def test_opposite_keys_cancel(self):
        self.assertEqual(self.cmd("I", "K"), Command())

    def test_shift_changes_speed_one_step_per_press_and_never_moves(self):
        self.assertEqual(self.cmd("SHIFT", "I"), Command())
        self.assertEqual(self.kb.speed("upper"), 75)
        self.cmd("SHIFT", "I")                               # still held: no second step
        self.assertEqual(self.kb.speed("upper"), 75)
        self.cmd("SHIFT")
        self.cmd("SHIFT", "I")
        self.assertEqual(self.kb.speed("upper"), 90)
        self.cmd("SHIFT")
        self.cmd("SHIFT", "I")
        self.assertEqual(self.kb.speed("upper"), 90)           # top step
        self.cmd()
        self.assertEqual(self.cmd("I").k, 127 - 90)

    def test_lower_and_upper_arm_speeds_are_separate(self):
        self.cmd("SHIFT", "U")                               # lower arm faster
        self.cmd("SHIFT")
        self.cmd("SHIFT", "K")                               # upper arm slower
        self.cmd()
        self.assertEqual((self.kb.speed("lower"), self.kb.speed("upper")), (75, 45))
        both = self.cmd("U", "I")
        self.assertEqual((both.j, both.k), (127 - 75, 127 - 45))     # up = below 127 for both

    def test_shift_w_is_drive_speed_not_drive(self):
        self.assertEqual(self.cmd("SHIFT", "S"), Command())
        self.assertEqual(self.kb.speed("drive"), 43)
        self.assertEqual(self.kb.speed("upper"), 60)
        self.assertFalse(self.kb.wants_control())

    def test_speeds_start_in_the_middle(self):
        self.assertEqual(self.kb.speeds_text(), "drive 3/5   lower 3/5   upper 3/5   wrist 3/5")

    def test_space_is_all_stop(self):
        self.assertEqual(self.cmd("SPACE", "W", "I"), Command())

    def test_only_proven_controls_reach_the_radio(self):
        # Lights is the one control never proven (the robot has none): it must not reach the radio.
        class LightsAndArm(Keyboard):
            def tick(self, health, now):
                return Command(k=67, lights=True)
        executive = Executive(default=LightsAndArm())
        sent = executive.command(healthy(0.0), 0.0)
        self.assertEqual(sent, Command(k=67))

    def test_all_keys_reach_the_radio(self):
        executive = Executive(default=self.kb)
        self.kb.observe(frozenset({"W", "D", "U", "I", "O", "P", "RIGHT"}))
        sent = executive.command(healthy(0.0), 0.0)
        self.assertEqual(sent.axes(), frozenset({"Y", "X", "J", "K", "B", "grip", "pan"}))


class FrameTests(unittest.TestCase):
    def test_rest_frame_is_the_ocu_rest_frame(self):
        self.assertEqual(build_radio_frame(Command(), e=4),
                         b"U001X127Y127J127K127A127B127C08D01E00004F0L127\r\n")

    def test_e_bits_ride_on_the_heartbeat(self):
        # Values as the OCU sent them on 2026-12-04 (logs/sniff_20261204_*)
        self.assertIn(b"E00132", build_radio_frame(Command(grip=1), e=4))        # +128 open
        self.assertIn(b"E00260", build_radio_frame(Command(grip=-1), e=4))       # +256 close
        self.assertIn(b"E05124", build_radio_frame(Command(lights=True), e=4100))  # +1024
        self.assertIn(b"A061", build_radio_frame(Command(a=61, pan=True), e=4))
        self.assertIn(b"E00068", build_radio_frame(Command(a=61, pan=True), e=4))   # +64 pan
        self.assertIn(b"E00004", build_radio_frame(Command(a=192, pan=False), e=4))  # tilt: no bit

    def test_only_keeps_allowed_controls(self):
        cmd = Command(x=100, k=67, grip=1, a=90, pan=True)
        self.assertEqual(cmd.axes(), frozenset({"X", "K", "grip", "pan"}))
        self.assertEqual(cmd.only({"K"}), Command(k=67))


if __name__ == "__main__":
    unittest.main()
