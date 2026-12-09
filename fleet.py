"""Many robots, one operator: the layer above each robot's Executive.

fleet.json names every robot and where its bytes go, the port of its OCU's ESP32 or "sim":
    {"1387": "COM6", "2445": "sim", "1365": "sim"}

Every Robot keeps its own RadioLink and Executive, so each one still has its own tilt guard and its
own OCU override. The Fleet only hands out work: run("wave", ["1387", "2445"]) starts a fresh wave on
each named robot in the same 110 ms tick. Each robot gets into its start pose at its own pace, then
a StartGate holds it at rest until all are in position, and the timed part starts on the same tick
everywhere. A robot that refuses (tilted, no telemetry, OCU in charge) says why, and the others go on.
"""

import json
from pathlib import Path

from executive import Executive
from functions.health import telemetry_line
from link.frame import Command
from link.robot import RadioLink

FLEET_FILE = Path(__file__).resolve().parent / "fleet.json"


def load_fleet(path: Path = FLEET_FILE) -> dict[str, str]:
    """Robot name -> port, in file order."""
    robots = json.loads(Path(path).read_text(encoding="utf-8"))
    if not robots:
        raise ValueError(f"{path} names no robots")
    return {str(name): str(port) for name, port in robots.items()}


class Robot:
    """One robot: its port, its radio session and its Executive."""

    def __init__(self, name: str, port):
        self.name = name
        self.port = port
        self.link = RadioLink(port.write)
        self.executive = Executive()
        self.frames = []        # $200x telemetry lines that arrived in the last step, for the LCD
        self._lines = b""
        self._last_reason = ""

    @property
    def health(self):
        return self.link.health

    def step(self, i: int, t: float, now: float) -> list[str]:
        """One 110 ms tick: read what arrived, decide, write one packet cycle. Returns notes."""
        notes = []
        data = self.port.read()
        for event in self.link.feed(data, now):
            if event == "override":
                self.executive.on_override()
                notes.append("OCU override: routine cancelled, laptop waits")
            else:
                self.executive.clear_override()
                notes.append("OCU released")
        self.frames = self._telemetry_lines(data)
        self.link.write_cycle(self.executive.command(self.health, now), i, t)
        if self.executive.reason != self._last_reason:
            self._last_reason = self.executive.reason
            if self.executive.reason:
                notes.append(self.executive.reason)
        return notes

    def start(self, behavior, now: float) -> str:
        """Hand this robot a routine. Returns what happened, for the operator."""
        started = self.executive.start(behavior, now, self.health)
        self._last_reason = self.executive.reason      # reported here, not again by step()
        return f"run {behavior.name}" if started else f"refused, {self.executive.reason}"

    def rest(self, i: int) -> None:
        """One rest cycle without the start-up extras, for when the laptop lets go."""
        self.link.write_cycle(Command(), i, 0.0, boot=False)

    def state(self, now: float) -> str:
        """The link as the operator needs it: who has the robot and can it take commands."""
        if self.executive.ocu_override:
            return "OCU has the radio"
        if self.health.at is None:
            return "no telemetry (not linked?)"
        if not self.health.fresh(now):
            return "telemetry lost"
        if not self.health.active(now):
            return "linked, robot not taking commands"
        return "linked"

    def _telemetry_lines(self, data: bytes) -> list[bytes]:
        self._lines += data
        *whole, self._lines = self._lines.split(b"\n")
        if len(self._lines) > 1024:
            self._lines = b""
        return [frame for frame in map(telemetry_line, whole) if frame is not None]


class StartGate:
    """One fleet run: each robot calls its ticket every tick once it is in position, and all are let
    go on the same tick, when every robot still running the routine has arrived. A robot that
    refused, failed or was stopped is not waited for."""

    def __init__(self):
        self.members = {}       # robot name -> the behavior it was given
        self.arrived = set()
        self.open = False

    def ticket(self, name: str, behavior):
        self.members[name] = behavior

        def ready() -> bool:
            self.arrived.add(name)
            return self.open
        return ready

    def update(self, robots: dict) -> list[str]:
        """Once per tick, before any robot steps, so all see the same answer this tick.
        Returns the robots it lets go, the tick it opens."""
        still = {name for name, b in self.members.items() if robots[name].executive.behavior is b}
        self.open = still <= self.arrived
        return sorted(still) if self.open else []


class Fleet:
    def __init__(self, robots: list[Robot], routines: dict):
        self.robots = {robot.name: robot for robot in robots}
        self.routines = routines
        self.gates = []         # runs still waiting for robots to get into position

    def run(self, routine: str, names, now: float) -> list[str]:
        """Start a fresh copy of the routine on each named robot, this tick. With two or more, the
        timed part waits until all of them are in position."""
        gate = StartGate() if len(names) > 1 else None
        notes = []
        for name in names:
            behavior = self.routines[routine]()
            if gate is not None:
                behavior.sync(gate.ticket(name, behavior))
            notes.append(f"{name}: {self.robots[name].start(behavior, now)}")
        if gate is not None:
            self.gates.append(gate)
        return notes

    def stop(self, names, why: str = "Stop button") -> None:
        for name in names:
            self.robots[name].executive.cancel(why)

    def step(self, i: int, t: float, now: float) -> list[str]:
        """Tick every robot once. Notes come back as "<name>: <note>"."""
        notes = []
        for gate in self.gates:
            notes += [f"{name}: in position, starting together" for name in gate.update(self.robots)]
        self.gates = [gate for gate in self.gates if not gate.open]
        return notes + [f"{name}: {note}" for name, robot in self.robots.items() for note in robot.step(i, t, now)]
