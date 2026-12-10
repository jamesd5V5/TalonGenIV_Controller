"""A stalled Bluetooth write gives up instead of freezing the loop."""

import unittest

import serial

from link.port import SKIP_AFTER_STALL_S, GuardedWrite


class GuardedWriteTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.sent = []
        self.stuck = False

        def write(blob):
            if self.stuck:
                raise serial.SerialTimeoutException("Write timeout")
            self.sent.append(blob)
        self.write = GuardedWrite(write, clock=lambda: self.now)

    def test_writes_go_through_while_the_link_is_fine(self):
        self.write(b"a")
        self.write(b"b")
        self.assertEqual(self.sent, [b"a", b"b"])
        self.assertEqual(self.write.stalled(), 0)

    def test_a_stall_is_counted_not_raised_and_the_next_writes_are_skipped(self):
        self.stuck = True
        self.write(b"a")                                # times out: no exception
        self.stuck = False
        self.now += 0.11
        self.write(b"b")                                # inside the skip window: not sent
        self.assertEqual(self.sent, [])
        self.assertEqual(self.write.stalled(), 2)
        self.assertEqual(self.write.stalled(), 0)       # reading the count clears it
        self.now += SKIP_AFTER_STALL_S
        self.write(b"c")
        self.assertEqual(self.sent, [b"c"])


if __name__ == "__main__":
    unittest.main()
