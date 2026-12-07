"""One radio command: every control the robot has, at rest by default.

Field meanings come from the OCU's DB9 copy (docs/COMMAND_MAP.md, 2026-11-24). The radio
line carries the same letters inside packets (link/packet.py). Every control but lights has moved
the robot from the laptop. An axis joins PROVEN_AXES only after a `send` test moves the robot.
"""

from dataclasses import dataclass, replace

PERIOD_S = 0.110
# E at rest on the radio line, drive dial off its slowest notch (logs/sniff_20261204_*): 4100, 4, 4.
# Bit 2 (4) is always on; bit 12 (4096) every 3rd frame. The 12-01 captures also had bit 13
# (8192): drive dial at slowest = creep mode, where the robot barely moves. The laptop never sends it.
RADIO_E_PATTERN = [4100, 4, 4]
END_REST_FRAMES = 10
MAX_AXIS_OFFSET = 64        # send's test cap: 127 +/- 64

E_PAN = 64            # bit 6: A means pan (off = tilt)
E_GRIP_OPEN = 128     # bit 7, while held
E_GRIP_CLOSE = 256    # bit 8, while held
E_LIGHTS = 1024       # bit 10, while held (the OCU's lights button)

# Every control the laptop knows, by name.
AXES = ("X", "Y", "J", "K", "B", "pan", "tilt", "grip", "lights")

# Moved the robot from a laptop packet. Add a name only after a send test moves the robot.
# K 2026-12-01; J 2026-12-04 (J067 for 1 s raised h 82 -> 96); Y X B pan tilt grip 2026-12-04, after
# the drive binary copy was filled (send --move/--press, robot on blocks). Lights: the robot has none.
PROVEN_AXES = frozenset({"K", "J", "Y", "X", "B", "pan", "tilt", "grip"})
KNOWN_TELEMETRY = frozenset({"d", "e", "f", "g", "h", "i"})


@dataclass(frozen=True)
class Command:
    """Rates, not positions. 127 is stop for every proportional field.

    x: turn (left < 127 < right)        y: drive (back < 127 < forward)
    j: lower arm (1 = up, 255 = down)   k: upper arm (up < 127 < down)
    b: wrist (CCW < 127 < CW)
    a: camera pan or tilt, chosen by pan (True = pan: left < 127 < right; False = tilt: down < 127 < up)
    grip: -1 close, 0 rest, +1 open     lights: True while held
    """

    x: int = 127
    y: int = 127
    j: int = 127
    k: int = 127
    a: int = 127
    b: int = 127
    pan: bool = False
    grip: int = 0
    lights: bool = False

    @staticmethod
    def rest() -> "Command":
        return Command()

    def axes(self) -> frozenset:
        """Names of the controls this command moves."""
        used = {name for name, value in (("X", self.x), ("Y", self.y), ("J", self.j),
                                         ("K", self.k), ("B", self.b)) if value != 127}
        if self.a != 127:
            used.add("pan" if self.pan else "tilt")
        if self.grip:
            used.add("grip")
        if self.lights:
            used.add("lights")
        return frozenset(used)

    def only(self, allowed) -> "Command":
        """This command with every control outside `allowed` put back to rest."""
        cut = self.axes() - set(allowed)
        if not cut:
            return self
        changes = {}
        for name, field in (("X", "x"), ("Y", "y"), ("J", "j"), ("K", "k"), ("B", "b")):
            if name in cut:
                changes[field] = 127
        if "pan" in cut or "tilt" in cut:
            changes["a"], changes["pan"] = 127, False
        if "grip" in cut:
            changes["grip"] = 0
        if "lights" in cut:
            changes["lights"] = False
        return replace(self, **changes)

    def e_bits(self) -> int:
        bits = 0
        if self.a != 127 and self.pan:
            bits |= E_PAN
        if self.grip > 0:
            bits |= E_GRIP_OPEN
        elif self.grip < 0:
            bits |= E_GRIP_CLOSE
        if self.lights:
            bits |= E_LIGHTS
        return bits


def build_radio_frame(cmd: Command = Command(), e: int = 4) -> bytes:
    """ASCII command carried in the third radio packet. U001 = light brightness knob at its lowest."""
    return (f"U001X{cmd.x:03d}Y{cmd.y:03d}J{cmd.j:03d}K{cmd.k:03d}A{cmd.a:03d}B{cmd.b:03d}"
            f"C08D01E{e | cmd.e_bits():05d}F0L127\r\n").encode("ascii")
