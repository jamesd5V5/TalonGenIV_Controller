"""Who is in charge of the robot, tick by tick.

One routine (a dance, a recording) at a time. When none runs, the default behavior (the keys) drives.
Cancelling a routine never resumes it. An OCU override sends rest and starts nothing until the
ESP32 reports release.

Guards are Functions that can veto a routine (e.g. the tilt guard): a routine won't start while
one reports a problem now (guard.instant), and a running one is stopped once the guard confirms
it (guard(health)). They never stop the keys, so the operator can always drive out of trouble.
"""

from functions.attitude import TiltGuard
from link.frame import KNOWN_TELEMETRY, PROVEN_AXES, Command


class Executive:
    def __init__(self, default=None, guards=None):
        self.default = default
        self.guards = tuple(guards) if guards is not None else (TiltGuard(),)
        self.behavior = None
        self.reason = ""
        self.ocu_override = False
        if default is not None:
            default.start(0.0)

    @staticmethod
    def check(behavior) -> str:
        """Why this behavior cannot run on this robot, or "" if it can."""
        missing = sorted(behavior.needs_axes - PROVEN_AXES)
        if missing:
            return f"needs {', '.join(missing)} (not proven on the radio)"
        unknown = sorted(behavior.needs_telemetry - KNOWN_TELEMETRY)
        if unknown:
            return f"needs telemetry {', '.join(unknown)} (not mapped)"
        return ""

    def vetoed(self, health, instant: bool = False) -> str:
        """The first guard's objection, or "". instant: this frame alone, no confirming."""
        if health is None:
            return ""
        calls = (getattr(g, "instant", g) if instant else g for g in self.guards)
        return next((why for why in (call(health) for call in calls) if why), "")

    def start(self, behavior, now: float, health=None) -> bool:
        if self.ocu_override:
            why = "OCU has the radio"
        elif self.behavior is not None:
            why = f"{self.behavior.name} is running, stop it first"
        else:
            why = self.check(behavior) or self.vetoed(health, instant=True)
        if not why:
            behavior.start(now)
            if behavior.status == "running":
                self.behavior = behavior
                self.reason = ""
                return True
            why = behavior.reason or "did not start"
        behavior.status = "failed"
        behavior.reason = why
        self.reason = f"{behavior.name}: {why}"
        return False

    def cancel(self, why: str = "stopped") -> None:
        """Forget the running routine. The default behavior drives from the next tick.
        Nothing is locked out afterwards (use on_override for that)."""
        if self.behavior is not None:
            self.behavior.cancel()
            self.behavior.reason = why
            self.reason = f"{self.behavior.name} cancelled: {why}"
        self.behavior = None

    def on_override(self) -> None:
        """The ESP32 reported `# OCU OVERRIDE`: cancel, and send rest until it reports release."""
        self.ocu_override = True
        self.cancel("OCU override")

    def clear_override(self) -> None:
        """The ESP32 will accept laptop bytes again. The cancelled routine stays cancelled."""
        self.ocu_override = False

    def in_charge(self) -> str:
        if self.ocu_override:
            return "OCU"
        if self.behavior is not None:
            return self.behavior.name
        return self.default.name if self.default is not None else "nothing"

    def command(self, health, now: float) -> Command:
        if self.ocu_override:
            return Command()
        if self.behavior is not None:
            why = self.vetoed(health)
            if why:
                self.behavior.status, self.behavior.reason = "failed", why
                self.reason = f"{self.behavior.name} stopped: {why}"
                self.behavior = None
                return Command()
            cmd = self.behavior.tick(health, now)
            if self.behavior.status != "running":
                self.reason = f"{self.behavior.name} {self.behavior.status}: {self.behavior.reason}"
                self.behavior = None
                return Command()
        elif self.default is not None:
            cmd = self.default.tick(health, now)
        else:
            return Command()
        if not health.active(now):
            return Command()
        return cmd.only(PROVEN_AXES)   # an unproven control never reaches the radio
