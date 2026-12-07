"""Layered recording in the hub: record a take, then add layers on top while earlier ones replay.

    Record       layer 1: drive with the keys (the pause before the first key is trimmed)
    Stop rec     the take becomes a layer
    Layer        reset: drive played backwards (approximate), then lower arm, then upper arm back
                 to their angles at the start (closed loop). Then touch up with the keys.
    Go / Enter   3-2-1, then the layers so far replay while you record the next one. Controls an
                 earlier layer used are its own (greyed for you); the rest are yours.
    Redo / R     throw away the take in progress (only that one), reset, try again
    click a layer  pick it to redo: Layer (or R) resets, and Go records it again while every
                 other layer replays, earlier and later ones alike. Click it again: back to
                 "new layer on top"
    Play         preview: reset (from Touch-up: no reset), then all layers together. Not saved.
                 Space, Stop, a key or the OCU stops it
    Undo layer   drop the last finished layer
    Save         merge the layers into one recording ("taught: <name>")
    Discard      drop everything

Why a reset and not "just play it backwards": on 2026-12-04 each drive pulse lost ~0.8 s to track
startup and the robot turned ~2x faster right than left, so a reversed drive lands near, not on,
the start. The operator can see it and fixes the rest. The arm has angle sensors, so it goes back
exactly. Camera and gripper have no sensors: put them back by hand if a layer moved them.
"""

from dataclasses import replace

from behaviors.arm_to import back_to
from behaviors.base import Behavior
from behaviors.dances import SENSOR_BAND, Dance, command_at as at
from behaviors.recording import MAX_RECORD_S, Recorder
from behaviors.sequence import Sequence
from link.frame import AXES, Command

COUNTDOWN_S = 3.0
BAR = 32                      # characters in a layer's time bar
ORDER = ("X", "Y", "J", "K", "B", "pan", "tilt", "grip", "lights")
NAMES = {"X": "drive", "Y": "drive", "J": "lower arm", "K": "upper arm", "B": "wrist",
         "pan": "camera", "tilt": "camera", "grip": "gripper", "lights": "lights"}
FIELDS = {"X": ("x",), "Y": ("y",), "J": ("j",), "K": ("k",), "B": ("b",), "pan": ("a", "pan"),
          "tilt": ("a", "pan"), "grip": ("grip",), "lights": ("lights",)}


def owned(steps) -> frozenset:
    """The controls a layer uses. Pan and tilt share one field (A), so they go together."""
    axes = set().union(*(cmd.axes() for _, cmd in steps)) if steps else set()
    if axes & {"pan", "tilt"}:
        axes |= {"pan", "tilt"}
    return frozenset(axes)


def overlay(base: Command, top: Command, axes) -> Command:
    """base, with top's values for these controls."""
    return replace(base, **{f: getattr(top, f) for axis in axes for f in FIELDS[axis]})


def length(steps) -> float:
    return sum(sec for sec, _ in steps)


def merge(layers, until: float | None = None) -> list:
    """One step list from layers [(axes, steps)], each layer owning its axes. Cut at `until`."""
    cuts = {0.0}
    for _, steps in layers:
        t = 0.0
        for sec, _ in steps:
            t += sec
            cuts.add(round(t, 6))
    end = max(cuts)
    if until is not None:
        end = min(end, until)
        cuts = {c for c in cuts if c < end} | {end}
    cuts = sorted(cuts)
    out = []
    for a, b in zip(cuts, cuts[1:]):
        cmd = Command()
        for axes, steps in layers:
            cmd = overlay(cmd, at(steps, (a + b) / 2), axes)
        if out and out[-1][1] == cmd:
            out[-1] = (out[-1][0] + (b - a), cmd)
        else:
            out.append((b - a, cmd))
    out = [(round(sec, 3), cmd) for sec, cmd in out if round(sec, 3) > 0]
    while out and out[-1][1] == Command():
        out.pop()
    return out


def describe_axes(axes) -> str:
    return ", ".join(dict.fromkeys(NAMES.get(a, a) for a in sorted(axes, key=lambda a: ORDER.index(a)
                                                                   if a in ORDER else 99)))


def bar(steps, total: float, width: int = BAR) -> str:
    """A layer in time: # moving, . resting, blank after its end. Same scale for every layer."""
    end, out = length(steps), []
    for c in range(width):
        t = (c + 0.5) * total / width
        out.append(" " if t >= end else ("#" if at(steps, t) != Command() else "."))
    return "".join(out)


def reverse_drive(steps) -> list:
    """The drive part of steps, backwards: last move first, each turned the other way."""
    def flip(v: int) -> int:
        return max(1, min(255, 254 - v))
    return [(sec, Command(x=flip(cmd.x), y=flip(cmd.y))) for sec, cmd in reversed(steps)
            if cmd.x != 127 or cmd.y != 127]


class Overdub(Behavior):
    """The default behavior while a layer records: earlier layers replay, the keys add the rest."""
    name = "layer"

    def __init__(self, keyboard, base_steps, base_axes):
        super().__init__()
        self.keyboard, self.base_steps, self.base_axes = keyboard, base_steps, frozenset(base_axes)
        self.free = frozenset(AXES) - self.base_axes

    def start(self, now: float) -> None:
        super().start(now)
        self.t0 = now

    def tick(self, health, now: float) -> Command:
        keys = self.keyboard.tick(health, now).only(self.free)
        self.reason = self.keyboard.reason
        return overlay(keys, at(self.base_steps, now - self.t0), self.base_axes)


class Studio:
    """The layered-recording state machine. The hub's 110 ms loop calls it; it owns no thread."""

    def __init__(self, executive, keyboard):
        self.executive, self.keyboard = executive, keyboard
        self.recorder = Recorder()
        self.mode = "idle"        # idle, recording, between, resetting, touchup, countdown
        self.layers = []          # [(axes, steps)]
        self.target = None        # index of the layer being redone; None: a new layer on top
        self.played = []          # what the robot did since the last reset (to drive it back)
        self.start_pose = {}
        self.prev_keys = frozenset()
        self.save_request = None  # (steps, start_pose) for the window to name and save

    # ---- state
    @property
    def busy(self) -> bool:
        """Running a routine from the dropdown is not allowed."""
        return self.mode in ("recording", "resetting", "countdown", "playing")

    def _others(self) -> list:
        """The layers that replay during the next take: all but the one being redone."""
        return [layer for n, layer in enumerate(self.layers) if n != self.target]

    def _slot(self) -> int:
        """The number of the layer the next take becomes."""
        return self.target + 1 if self.target is not None else len(self.layers) + 1

    def base(self):
        others = self._others()
        return merge(others), frozenset().union(*(a for a, _ in others)) if others else frozenset()

    def _to_keys(self) -> None:
        self.executive.default = self.keyboard

    # ---- requests (buttons) and keys
    def handle(self, kind: str, now: float, health, arg=None) -> str:
        if kind == "select" and self.mode == "between":
            pick = arg if isinstance(arg, int) and 0 <= arg < len(self.layers) else None
            self.target = None if pick == self.target else pick
            if self.target is None:
                return "next take: a new layer on top"
            return f"layer {self.target + 1} picked: Layer (or R) resets and records it again; the others stay"
        if kind == "record":
            return self._stop(now) if self.mode == "recording" else self._record(now, health)
        if kind == "layer" and self.mode == "between":
            return self._reset(now, health, "layer")
        if kind == "play" and self.mode in ("between", "touchup") and self.layers:
            return self._play(now, health)
        if kind == "go" and self.mode == "touchup":
            self.mode, self.countdown_end = "countdown", now + COUNTDOWN_S
            self.executive.default = None                      # rest, keys ignored
            return f"layer {self._slot()} in {COUNTDOWN_S:.0f} s: hands on the keys"
        if kind == "redo" and self.mode == "recording":
            self.played = self._played_so_far(now, take=self.recorder.stop(now, trim_start=False))
            return self._reset(now, health, "redo")
        if kind == "undo" and self.mode == "between" and self.layers:
            gone = self.target if self.target is not None else len(self.layers) - 1
            self.layers.pop(gone)
            self.target = None
            if not self.layers:
                self.mode = "idle"
                return "last layer removed: nothing left"
            return f"layer {gone + 1} removed, {len(self.layers)} left (renumbered)"
        if kind == "save" and self.mode == "between" and self.layers:
            self.save_request = (merge(self.layers), dict(self.start_pose))
            return ""
        if kind == "saved":
            self.layers, self.mode, self.target = [], "idle", None
            return ""
        if kind == "discard" and self.mode in ("between", "touchup"):
            self.layers, self.mode, self.target = [], "idle", None
            self._to_keys()
            return "recording discarded"
        return ""

    def keys(self, keys: frozenset, now: float, health) -> str:
        pressed = keys - self.prev_keys
        self.prev_keys = keys
        if "R" in pressed and self.mode == "recording":
            return self.handle("redo", now, health)
        if "R" in pressed and self.mode == "between":                # redo the picked layer
            return self.handle("layer", now, health)
        if "RETURN" in pressed and self.mode == "touchup":
            return self.handle("go", now, health)
        return ""

    # ---- every tick
    def tick(self, now: float, health) -> str:
        if self.mode == "playing" and self.executive.behavior is None:
            self.mode = "between"
            show = self.show
            # What the robot did during the preview, so the next reset can drive it back.
            self.played = (merge(self.layers, until=min(now - show.t0, show.duration))
                           if show.t0 is not None else [])
            if self.preview.status == "done":
                return "preview done: Layer / Play / Save / Undo / Discard"
            return f"preview stopped ({self.preview.reason}): Layer resets from here"
        if self.mode == "resetting" and self.executive.behavior is None:
            self.mode = "touchup"
            how = "reset done" if self.reset.status == "done" else f"reset {self.reset.status} ({self.reset.reason})"
            return f"{how}: touch up with the keys, then Go (Enter). Camera and gripper: by hand"
        if self.mode == "countdown" and now >= self.countdown_end:
            return self._begin_take(now)
        if self.mode == "recording":
            if self.recorder.elapsed(now) > MAX_RECORD_S:
                return self._stop(now, why=f"stopped at {MAX_RECORD_S:.0f} s")
            if self._others() and self.executive.vetoed(health):
                return self._abort(now, f"tilted: {self.executive.vetoed(health, instant=True)}")
        return ""

    def after_command(self, cmd: Command, now: float) -> None:
        if self.mode == "recording":
            self.recorder.add(cmd.only(self.free), now)

    def on_override(self, now: float) -> str:
        """The OCU took the radio: the take in progress is lost; the operator is in charge."""
        return self.all_stop(now, "OCU override")

    def all_stop(self, now: float, why: str) -> str:
        """Space, Stop or the OCU: a layer's replay is not a routine, so the executive's cancel
        would not stop it. Drop the take in progress; earlier layers are kept."""
        if self.mode in ("recording", "countdown"):
            return self._abort(now, why)
        return ""

    def status(self, now: float) -> str:
        n, slot = len(self.layers), self._slot()
        again = " again" if self.target is not None else ""
        if self.mode == "recording":
            return f"● REC layer {slot}{again}  {self.recorder.elapsed(now):.1f} s   (R: redo this take)"
        if self.mode == "countdown":
            return f"layer {slot}{again} starts in {max(0.0, self.countdown_end - now):.1f} s"
        if self.mode == "playing":
            if self.show.t0 is None:
                return "▶ preview: resetting to the start pose first..."
            return f"▶ preview  {min(now - self.show.t0, self.show.duration):.1f} / {self.show.duration:.1f} s   (Space: stop)"
        if self.mode == "resetting":
            return "resetting to the start pose..."
        if self.mode == "touchup":
            return f"touch up with the keys, then Go / Enter for layer {slot}{again}"
        if self.mode == "between":
            if self.target is not None:
                return f"layer {slot} picked: Layer or R to redo it   (click it again: new layer on top)"
            return (f"{n} layer{'s' if n != 1 else ''} ({length(merge(self.layers)):.1f} s): "
                    f"Layer / Save / Undo / Discard   (click a layer to redo it)")
        return ""

    def view(self, now: float) -> tuple:
        """Rows for the hub's layer list: (index or None, text, state); state rec, picked or ''."""
        live = self.mode in ("recording", "countdown")
        took = self.recorder.elapsed(now) if self.mode == "recording" else 0.0
        total = max([length(s) for _, s in self.layers] + [took, 1.0])
        rows = []
        for n, (axes, steps) in enumerate(self.layers):
            state = ("rec" if live else "picked") if n == self.target else ""
            mark = {"rec": "●", "picked": ">"}.get(state, " ")
            text = f"{mark} L{n + 1}  {describe_axes(axes):<20.20} |{bar(steps, total)}| {length(steps):5.1f} s"
            if state == "rec":
                text += "   recording again..."
            rows.append((n, text, state))
        if live and self.target is None:
            done = min(BAR, int(round(took / total * BAR)))
            what = f"recording {took:.1f} s" if self.mode == "recording" else "starting..."
            rows.append((None, f"● L{len(self.layers) + 1}  {'(new)':<20} |{'>' * done:<{BAR}}| {what}", "rec"))
        return tuple(rows)

    # ---- transitions
    def _record(self, now: float, health) -> str:
        if self.mode != "idle":
            return ""
        self.layers, self.played, self.target = [], [], None
        self.start_pose = {k: v for k, v in (("h", health.lower_deg), ("i", health.upper_deg)) if v is not None}
        self._to_keys()
        return self._begin_take(now)

    def _begin_take(self, now: float) -> str:
        base, base_axes = self.base()
        self.free = frozenset(AXES) - base_axes
        self.take_start = now
        self.recorder.start(now)
        self.mode = "recording"
        again = " again" if self.target is not None else ""
        if self._others():
            self.overdub = Overdub(self.keyboard, base, base_axes)
            self.overdub.start(now)
            self.executive.default = self.overdub
            return (f"recording layer {self._slot()}{again}: the other layers replay and keep "
                    f"{describe_axes(base_axes)}; the other keys are yours")
        self._to_keys()
        return f"recording layer {self._slot()}{again}: drive with the keys, Record again to stop"

    def _played_so_far(self, now: float, take) -> list:
        layers = self._others() + ([(owned(take), take)] if take else [])
        return merge(layers, until=now - self.take_start + 1e-6)

    def _stop(self, now: float, why: str = "") -> str:
        first = not self._others()
        take = self.recorder.stop(now, trim_start=first)
        self._to_keys()
        if not take:
            self.mode = "between" if self.layers else "idle"
            if self.target is not None:
                return f"nothing moved: layer {self.target + 1} kept as it was"
            return "nothing new moved: no layer added"
        self.played = take if first else self._played_so_far(now, take)
        if self.target is not None:
            n = self.target + 1
            self.layers[self.target] = (owned(take), take)
            self.target = None
        else:
            self.layers.append((owned(take), take))
            n = len(self.layers)
        self.mode = "between"
        return (f"layer {n} recorded{' (' + why + ')' if why else ''}: {length(take):.1f} s, "
                f"{', '.join(sorted(owned(take)))}. Layer / Save / Undo / Discard")

    def _abort(self, now: float, why: str) -> str:
        take = self.recorder.stop(now, trim_start=False) if self.mode == "recording" else []
        self.played = self._played_so_far(now, take) if self.mode == "recording" else self.played
        self._to_keys()
        self.mode = "between" if self.layers else "idle"
        return f"layer {self._slot()} take dropped: {why}"

    def _play(self, now: float, health) -> str:
        """All layers together, from the start pose. Nothing is recorded or changed."""
        self._to_keys()
        parts = self._reset_parts() if self.mode == "between" else []      # touch-up: already there
        self.show = Dance("preview", merge(self.layers), start_i=None, band=SENSOR_BAND)
        self.preview = Sequence("preview", parts + [self.show])
        if not self.executive.start(self.preview, now, health):
            return f"preview refused: {self.executive.reason}"
        self.mode = "playing"
        return f"preview: {'reset, then ' if parts else ''}{len(self.layers)} layer(s), {self.show.duration:.1f} s"

    def _reset_parts(self) -> list:
        """Drive back what was played since the last reset, then lower arm, then upper arm."""
        parts = []
        back = reverse_drive(self.played)
        if back:
            parts.append(Dance("drive back", back, start_i=None))
        parts += back_to(self.start_pose)
        self.played = []
        return parts

    def _reset(self, now: float, health, why: str) -> str:
        self._to_keys()
        parts = self._reset_parts()
        self.reset = Sequence("reset", parts)
        if not parts or not self.executive.start(self.reset, now, health):
            self.mode = "touchup"
            return ("nothing to reset" if not parts else f"reset refused: {self.executive.reason}") + \
                   ": touch up with the keys, then Go (Enter)"
        self.mode = "resetting"
        what = "redo" if why == "redo" else (f"redo layer {self._slot()}" if self.target is not None
                                             else "next layer")
        return f"{what}: resetting (drive back, then arm)"
