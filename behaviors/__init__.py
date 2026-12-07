"""Behaviors ask for a command. They do not open a port."""

from behaviors.arm_to import ArmTo
from behaviors.dances import DANCES, Dance
from behaviors.face_heading import FaceHeading
from behaviors.keyboard import Keyboard

# What the hub's dropdown offers: name -> a fresh behavior for each run.
ROUTINES = {name: (lambda name=name: Dance(name)) for name in DANCES}
ROUTINES["upper arm to i=40"] = lambda: ArmTo(40)
ROUTINES["upper arm to i=90"] = lambda: ArmTo(90)
ROUTINES["face north"] = lambda: FaceHeading(target=0, name="face north")
ROUTINES["turn around"] = lambda: FaceHeading(turn_by=180, name="turn around")


def all_routines() -> dict:
    """ROUTINES plus every saved recording, as "taught: <name>"."""
    from behaviors import recording
    routines = dict(ROUTINES)
    for name, (steps, start) in recording.load_all().items():
        routines[recording.PREFIX + name] = lambda n=name, s=steps, p=start: recording.replay(n, s, p)
    return routines


__all__ = ["ArmTo", "DANCES", "Dance", "FaceHeading", "Keyboard", "ROUTINES", "all_routines"]
