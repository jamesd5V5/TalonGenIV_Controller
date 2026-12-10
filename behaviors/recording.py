"""Teach by demonstration: record what the keys send, replay it as a routine.

In the hub, Record starts; drive with the keys (you are the sensor: stop when it looks right);
Record again stops and asks for a name. The recording is saved as timed steps in
recordings/<name>.json and appears in the dropdown as "taught: <name>". A replay is a Dance
built from those steps: open loop, run once, cancelled like any routine, under the tilt guard.

Why: "turn around" by compass overshot (the compass is ~2 s late and not linear, 2026-12-04).
A recorded turn already contains the robot's real startup delay, rate and coast.
It is open loop, so floor and battery change where it ends: re-record on the day.

Speeds are baked in: the replay sends exactly the values the keys sent.
"""

import json
import re
import time
from dataclasses import asdict, fields
from pathlib import Path

from behaviors.dances import FOLD_LIMIT, REPLAY_BAND, Dance
from link.frame import Command

RECORDINGS_DIR = Path(__file__).resolve().parent.parent / "recordings"
MAX_RECORD_S = 120.0
PREFIX = "taught: "
START_MARGIN = 10     # a replay starts at least this far below the fold limit
_DEFAULTS = asdict(Command())


class Recorder:
    """Collects (seconds, Command) steps from the commands sent each tick."""

    def __init__(self):
        self.recording = False
        self.steps = []

    def start(self, now: float) -> None:
        self.recording = True
        self.steps = []
        self.t0 = now
        self.seg_cmd, self.seg_start = Command(), now

    def elapsed(self, now: float) -> float:
        return now - self.t0 if self.recording else 0.0

    def add(self, cmd: Command, now: float) -> None:
        """Call every tick with the command just sent."""
        if not self.recording or cmd == self.seg_cmd:
            return
        self.steps.append((now - self.seg_start, self.seg_cmd))
        self.seg_cmd, self.seg_start = cmd, now

    def stop(self, now: float, trim_start: bool = True) -> list:
        """Finish. Returns the steps without the rest after the last move, and (trim_start) before
        the first. A layer on top of others keeps its start: it must stay in step with them."""
        if not self.recording:
            return []
        self.steps.append((now - self.seg_start, self.seg_cmd))
        self.recording = False
        steps = [(round(sec, 3), cmd) for sec, cmd in self.steps if sec > 0]
        while trim_start and steps and steps[0][1] == Command():
            steps.pop(0)
        while steps and steps[-1][1] == Command():
            steps.pop()
        return steps


def _slug(name: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-") or "recording"


def save(name: str, steps: list, folder: Path | None = None, start: dict | None = None, layers: int = 1) -> Path:
    """start: the arm angles when recording began, e.g. {"h": 82, "i": 40}."""
    folder = folder or RECORDINGS_DIR
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{_slug(name)}.json"
    data = {
        "name": name,
        "recorded": time.strftime("%Y-%m-%d %H:%M:%S"),
        "seconds": round(sum(sec for sec, _ in steps), 2),
        "layers": layers,
        "start": start or {},
        "steps": [{"s": sec, **{k: v for k, v in asdict(cmd).items() if v != _DEFAULTS[k]}}
                  for sec, cmd in steps],
    }
    path.write_text(json.dumps(data, indent=1), encoding="utf-8")
    return path


def load(path: Path) -> tuple[str, list, dict]:
    """(name, steps, start pose)."""
    data = json.loads(path.read_text(encoding="utf-8"))
    known = {f.name for f in fields(Command)}
    steps = [(float(st["s"]), Command(**{k: v for k, v in st.items() if k in known})) for st in data["steps"]]
    start = {k: int(v) for k, v in data.get("start", {}).items() if k in ("h", "i")}
    return data["name"], steps, start


def load_all(folder: Path | None = None) -> dict:
    """name -> (steps, start pose), for every readable recording. A broken file is skipped."""
    folder = folder or RECORDINGS_DIR
    out = {}
    for path in sorted(folder.glob("*.json")) if folder.exists() else []:
        try:
            name, steps, start = load(path)
            if steps:
                out[name] = (steps, start)
        except (ValueError, KeyError, TypeError):
            continue
    return out


def replay(name: str, steps: list, start: dict | None = None):
    """A Dance of the steps. If they move the arm and the start pose is known, the arm first goes
    back to it (lower arm, then upper: i is relative to the lower arm), so it looks the same every
    time. Drive has no position sensor: where the robot stands is up to the operator."""
    dance = Dance(PREFIX + name, steps, start=None, band=REPLAY_BAND)
    if not dance.uses_arm or not start:
        return dance
    from behaviors.arm_to import back_to        # arm_to -> dances -> here: import late
    from behaviors.sequence import Sequence
    if start.get("i", 0) > FOLD_LIMIT - START_MARGIN:     # taught more folded than a replay may go
        start = {**start, "i": FOLD_LIMIT - START_MARGIN}
    return Sequence(PREFIX + name, back_to(start) + [dance])
