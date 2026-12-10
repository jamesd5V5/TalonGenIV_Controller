"""Behaviors run one after another, as one behavior: the executive sees a single routine.

Used for the layer reset (drive back, then lower arm, then upper arm) and for replaying a taught
recording from its start pose. Done when the last part is done; failed when any part fails.
"""

from behaviors.base import Behavior
from link.frame import Command


class Sequence(Behavior):
    def __init__(self, name: str, parts: list):
        super().__init__()
        self.name = name
        self.parts = [p for p in parts if p is not None]
        self.needs_axes = frozenset().union(*(p.needs_axes for p in self.parts))
        self.needs_telemetry = frozenset().union(*(p.needs_telemetry for p in self.parts))
        self.timed = any(p.timed for p in self.parts)

    def start(self, now: float) -> None:
        super().start(now)
        self.index = 0
        if self.parts:
            self.parts[0].start(now)

    def tick(self, health, now: float) -> Command:
        while self.index < len(self.parts):
            part = self.parts[self.index]
            if part.status == "running":
                cmd = part.tick(health, now)
                if part.status == "running":
                    self.reason = f"{self.name}: {part.reason or part.name}"
                    return cmd
            if part.status != "done":
                self.status, self.reason = "failed", f"{part.name}: {part.reason}"
                return Command()
            self.index += 1
            if self.index < len(self.parts):
                self.parts[self.index].start(now)
        self.status, self.reason = "done", "finished"
        return Command()

    def sync(self, gate) -> None:
        for part in self.parts:
            part.sync(gate)

    def cancel(self) -> None:
        if self.status == "running" and self.index < len(self.parts):
            self.parts[self.index].cancel()
        super().cancel()
