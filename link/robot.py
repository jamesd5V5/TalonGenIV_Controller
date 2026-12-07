"""One robot's radio session: read telemetry and status, write packet cycles.

The ESP32 decides who owns the radio. This class only notices that decision
(`# OCU OVERRIDE` / `# OCU RELEASED` on the USB serial) and writes bytes.
"""

from link import packet
from link.frame import RADIO_E_PATTERN, Command, build_radio_frame
from functions.health import Health, ingest

_OVERRIDE = b"# OCU OVERRIDE"
_RELEASED = b"# OCU RELEASED"


class RadioLink:
    def __init__(self, write):
        self.write = write
        self.health = Health()
        self.counter = 0
        self.extras = packet.BootExtras()
        self._buf = b""
        self._scanned = 0
        self._telem = b""

    def feed(self, data: bytes, now: float) -> list[str]:
        """Take bytes the robot (and the ESP32 status lines) just sent.

        Returns events in the order they arrived: "override" and "released".
        Each line is reported once.
        """
        self._buf += data
        events = []
        while True:
            rest = self._buf[self._scanned:]
            found = []
            for marker, name in ((_OVERRIDE, "override"), (_RELEASED, "released")):
                at = rest.find(marker)
                if at >= 0:
                    found.append((at, name, len(marker)))
            if not found:
                break
            at, name, length = min(found)
            events.append(name)
            self._scanned += at + length
        if len(self._buf) > 4000:
            drop = len(self._buf) - 2000
            self._buf = self._buf[drop:]
            self._scanned = max(0, self._scanned - drop)
        self._telem = ingest(self._telem + data, self.health, now)
        return events

    def write_cycle(self, command: Command, index: int, t: float, boot: bool = True) -> bytes:
        """One 110 ms cycle. boot=False is the trailing rest frames (no FIRE, no start-up text)."""
        frame = build_radio_frame(command, e=RADIO_E_PATTERN[index % 3])
        data, self.counter = packet.build_cycle(self.counter, frame)
        blob = (self.extras.due(t) if boot else b"") + data
        self.write(blob)
        return blob
