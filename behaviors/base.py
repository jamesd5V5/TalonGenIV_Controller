"""The small interface every behavior shares.

needs_axes       command fields that must already be proven on the radio line
needs_telemetry  telemetry fields the behavior reads (h, i, d, e), via functions/health.py
limits           telemetry bands that stop the behavior, e.g. {"i": (25, 110)}
status           idle, running, done, cancelled, or failed
gate             set by sync(): a timed behavior asks it before its first timed step (fleet.py)
timed            it has a timed part (a dance, a recording), so it can start in sync with others
"""


class Behavior:
    name = "behavior"
    needs_axes = frozenset()
    needs_telemetry = frozenset()
    limits = {}
    gate = None
    timed = False

    def __init__(self):
        self.status = "idle"
        self.reason = ""

    def start(self, now: float) -> None:
        self.status = "running"
        self.reason = ""

    def tick(self, health, now: float):
        return None

    def cancel(self) -> None:
        if self.status == "running":
            self.status = "cancelled"

    def sync(self, gate) -> None:
        """Start the timed part only when gate() says go, so several robots move together.
        Behaviors that steer to a goal (ArmTo, FaceHeading) have no timed part and ignore it."""
        self.gate = gate
