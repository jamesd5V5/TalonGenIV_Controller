"""The ESP32 boot drive lock's rewrite (link/drive_lock.py). No robot."""

import unittest

from link.drive_lock import burst_x, centre_x
from link.frame import Command, build_radio_frame
from link.packet import FIRE, build_cycle, split_packets

# Counters with 0x2A in them get escaped (5C 2A): the rewrite must keep that right.
COUNTERS = (0x0000, 0x1321, 0x2A10, 0x102A, 0x2A2A, 0xFFFE)


def cycle(x: int, counter: int, **fields) -> bytes:
    return build_cycle(counter, build_radio_frame(Command(x=x, **fields), e=4))[0]


class CentreXTests(unittest.TestCase):
    def test_every_x_becomes_the_ocu_s_own_x127_cycle(self):
        # X=41 puts 2A in the binary copy, X=171 puts it in the check byte.
        for counter in COUNTERS:
            want = cycle(127, counter, y=184, k=67)
            for x in range(1, 256):
                self.assertEqual(centre_x(cycle(x, counter, y=184, k=67)), want, f"x={x} counter={counter:04x}")

    def test_x127_and_other_messages_pass_unchanged(self):
        burst = FIRE + cycle(127, 0x2A10) + b"$2001stray" + cycle(127, 0x0005)
        self.assertEqual(centre_x(burst), burst)

    def test_a_bad_crc_packet_is_left_alone(self):
        bad = bytearray(cycle(39, 0x0100))
        bad[30] ^= 0xFF
        out = centre_x(bytes(bad))
        self.assertEqual(len(split_packets(out)), 2)          # the damaged one stays damaged

    def test_burst_x(self):
        self.assertEqual(burst_x(cycle(39, 0x2A2A)), 39)
        self.assertEqual(burst_x(FIRE), None)
        self.assertEqual(burst_x(cycle(39, 1) + cycle(122, 4)), 122)   # the last frame wins


if __name__ == "__main__":
    unittest.main()
