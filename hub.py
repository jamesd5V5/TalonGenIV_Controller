"""The hub: the LCD window drives one robot.

    python cli.py lcd --drive         the robot paired over Bluetooth; a click picks one if there are several
    python cli.py lcd COM7 --drive    the robot on this port (USB: add --baud 115200)

This is the only way the laptop drives the robot by keyboard. Close the window and the laptop stops
sending; the OCU gets the radio back.

    keys           every control (behaviors/keyboard.py), whenever no routine runs.
                   Only proven controls reach the radio; the window greys out the rest.
    Shift + key    that group's speed up / down (drive W/S, lower arm U/J, upper arm I/K, wrist O/L)
    dropdown+Run   run one routine (a dance, a recording) once, then back to the keys
    Record         record what the keys send; Record again (Stop rec) ends the take
    Layer / Go     reset, touch up with the keys, Go (or Enter): the layers so far replay while you
                   record the next one on top. Redo (or R) retries only the take in progress.
    Play           preview all layers from the start pose (not saved)
    Save           name it: recordings/<name>.json, "taught: <name>" in the dropdown
                   (behaviors/recording.py, behaviors/layering.py)
    Stop / Space   cancel the routine; Space also holds everything at rest
    control key    also cancels the routine, and drives at once
    OCU stick      the ESP32 gives the OCU the radio; the routine is cancelled, never resumed

Keys only count while the hub window is focused.

Threads: the Tk window is the main thread; it never touches the robot. Run and Stop go into
a queue that the 110 ms loop reads on its next tick, so one place decides every command.
"""

import ctypes
import queue
import sys
import threading
import time
from datetime import datetime

from behaviors import all_routines, recording
from behaviors.layering import Studio
from behaviors.keyboard import CONTROLS, Keyboard, read_keys
from executive import Executive
from functions.health import summary, telemetry_line
from link.frame import END_REST_FRAMES, PERIOD_S, PROVEN_AXES, Command
from link.port import STALL_HELP, WRITE_TIMEOUT_S, GuardedWrite
from link.robot import RadioLink
from telemetry.common import LOG_DIR


def status_line(executive: Executive, cmd: Command) -> str:
    """One line for the window: who is in charge, and what it is doing."""
    if executive.ocu_override:
        return "OCU has the radio (laptop waits for release)"
    if executive.behavior is not None:
        return executive.behavior.reason or executive.behavior.name
    keys = executive.default
    now = f"keys: {keys.reason or 'rest'}" if keys is not None else "rest"
    return f"{now}   |   last: {executive.reason}" if executive.reason else now


KEY_HELP = {"Y": "drive fwd / back", "X": "turn right / left", "J": "lower arm up / down",
            "K": "upper arm up / down", "B": "wrist CW / CCW", "grip": "gripper open / close",
            "pan": "camera pan R / L", "tilt": "camera tilt up / down"}


def describe(cmd: Command) -> str:
    """The non-rest fields of a command, e.g. "K067 grip+1", or "rest"."""
    parts = [f"{name}{value:03d}" for name, value in (("X", cmd.x), ("Y", cmd.y), ("J", cmd.j),
                                                      ("K", cmd.k), ("B", cmd.b)) if value != 127]
    if cmd.a != 127:
        parts.append(f"{'pan' if cmd.pan else 'tilt'}{cmd.a:03d}")
    if cmd.grip:
        parts.append("grip open" if cmd.grip > 0 else "grip close")
    if cmd.lights:
        parts.append("lights")
    return " ".join(parts) or "rest"


def choose_robot(robots: dict[str, str]) -> str:
    """The port of the robot to drive: the only one found, or the one clicked in a small window."""
    if not robots:
        sys.exit("No paired robots found (Bluetooth devices named OCU-<id>). Pair one in Windows "
                 "Bluetooth settings, or give its port: python cli.py lcd COM7 --drive")
    if len(robots) == 1:
        (name, port), = robots.items()
        print(f"Found robot {name} on {port}.")
        return port
    import tkinter as tk
    picked = []
    root = tk.Tk()
    root.title("Which robot?")
    root.configure(bg="#111")
    tk.Label(root, text="Drive which robot?", font=("Consolas", 12, "bold"), fg="#e6e6e6",
             bg="#111").pack(padx=20, pady=(14, 8))
    for name, port in robots.items():
        tk.Button(root, text=f"{name}   ({port})", font=("Consolas", 12), width=20,
                  command=lambda p=port: (picked.append(p), root.destroy())).pack(padx=20, pady=3)
    tk.Label(root, bg="#111").pack(pady=4)
    root.mainloop()
    if not picked:
        sys.exit("No robot picked.")
    return picked[0]


def run_hub(args) -> None:
    if sys.platform != "win32":
        sys.exit("The hub reads the keys with the Windows key API; run it on the Windows laptop")
    import serial
    import tkinter as tk
    from telemetry.lcd_view import LcdWindow

    keyboard = Keyboard()
    executive = Executive(default=keyboard)

    print(f"Hub on {args.port} {args.baud}. Proven controls: {', '.join(sorted(PROVEN_AXES))}. "
          f"Speeds start at the middle: {keyboard.speeds_text()}.")
    print("Pick a routine in the window and press Run. Stop, Space, a control key or an OCU stick cancels it.")
    if not args.yes:
        input("Robot on blocks, arm clear, someone at the power switch? Enter to start, Ctrl+C to quit. ")

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / f"hub_{datetime.now():%Y%m%d_%H%M%S}.log"
    log = open(log_path, "w", encoding="utf-8")
    log_lock = threading.Lock()
    log.write(f"# hub {args.port} {args.baud} 8N1, started {datetime.now():%Y-%m-%d %H:%M:%S}\n")

    def logw(text: str) -> None:
        with log_lock:
            log.write(text)
            log.flush()

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, args.baud, 0.05
    ser.write_timeout = WRITE_TIMEOUT_S
    ser.dtr = False   # no auto-reset of an ESP32 on USB
    ser.rts = False
    ser.open()
    ser.reset_input_buffer()

    writer = GuardedWrite(ser.write)
    link = RadioLink(writer)
    studio = Studio(executive, keyboard)
    routines = all_routines()
    rx_q: queue.Queue = queue.Queue()        # serial reader -> loop
    requests: queue.Queue = queue.Queue()    # window -> loop: ("run", name) or ("stop", None)
    to_window: queue.Queue = queue.Queue()   # loop -> window: ("frame", bytes) or ("status", (str, str))
    stop_reader = threading.Event()
    quit_req = threading.Event()
    driver_done = threading.Event()
    window = {"hwnd": None}

    def focused() -> bool:
        hwnd = window["hwnd"]
        return hwnd is not None and ctypes.windll.user32.GetForegroundWindow() == hwnd

    def reader():
        while not stop_reader.is_set():
            try:
                data = ser.read(ser.in_waiting or 1)
            except Exception:
                return
            if data:
                rx_q.put(data)

    def note(t: float, text: str) -> None:
        logw(f"{t:8.3f} # {text}\n")
        print(f"{t:6.1f} s  {text}")

    def driver():
        t0 = time.perf_counter()
        i = 0
        last_cmd = None
        last_reason = ""
        line_buf = b""
        stall_said = None
        try:
            while not quit_req.is_set():
                target = t0 + i * PERIOD_S
                now = time.perf_counter()
                if target > now:
                    time.sleep(target - now)
                now = time.perf_counter()
                t = now - t0

                keys = read_keys() if focused() else frozenset()
                for change in keyboard.observe(keys):
                    note(t, change)
                said = studio.keys(keys, now, link.health)          # R, Enter
                if said:
                    note(t, said)

                # 1. What the robot and the ESP32 said.
                while True:
                    try:
                        data = rx_q.get_nowait()
                    except queue.Empty:
                        break
                    logw(f"{t:8.3f} RX {data.hex(' ')}\n")
                    for event in link.feed(data, now):
                        if event == "override":
                            executive.on_override()
                            keyboard.require_release("OCU override, release the keys")
                            note(t, "OCU OVERRIDE: routine cancelled, laptop waits")
                            said = studio.on_override(now)
                            if said:
                                note(t, said)
                        elif event == "released":
                            executive.clear_override()
                            note(t, "OCU released: keys drive again")
                    line_buf += data
                    while b"\n" in line_buf:
                        one, _, line_buf = line_buf.partition(b"\n")
                        frame = telemetry_line(one)
                        if frame is not None:
                            to_window.put(("frame", frame))
                    if len(line_buf) > 1024:
                        line_buf = b""

                # 2. What the window asked for.
                while True:
                    try:
                        kind, name = requests.get_nowait()
                    except queue.Empty:
                        break
                    if kind in ("record", "layer", "go", "redo", "undo", "save", "saved", "discard", "select",
                                "play"):
                        said = studio.handle(kind, now, link.health, name)
                        if said:
                            note(t, said)
                        if studio.save_request is not None:
                            steps, start = studio.save_request
                            studio.save_request = None
                            to_window.put(("save", (steps, start, len(studio.layers))))
                    elif kind == "run" and studio.busy:
                        note(t, "refused: finish or stop the recording first")
                    elif kind == "run":
                        if executive.start(routines[name](), now, link.health):
                            note(t, f"run {name}")
                        else:
                            note(t, f"refused: {executive.reason}")
                    elif kind == "stop":
                        executive.cancel("Stop button")       # also stops a preview (Play)
                        said = studio.all_stop(now, "Stop button")
                        if said:
                            note(t, said)

                # 3. The laptop operator wins over a routine, the same tick.
                if "SPACE" in keys:
                    said = studio.all_stop(now, "Space")
                    if said:
                        note(t, said)
                if executive.behavior is not None and "SPACE" in keys:
                    executive.cancel("Space")
                elif executive.behavior is not None and keyboard.wants_control():
                    executive.cancel("key " + "+".join(sorted(keys)))

                # 4. One command, one packet cycle.
                said = studio.tick(now, link.health)               # reset done, countdown, limits
                if said:
                    note(t, said)
                cmd = executive.command(link.health, now)
                link.write_cycle(cmd, i, t, boot=True)
                if writer.stalled() and (stall_said is None or t - stall_said > 5.0):
                    stall_said = t
                    note(t, STALL_HELP)
                studio.after_command(cmd, now)
                if cmd != last_cmd:
                    logw(f"{t:8.3f} TX {describe(cmd)} ({executive.in_charge()})\n")
                    last_cmd = cmd
                if executive.reason != last_reason:
                    if executive.reason:
                        note(t, executive.reason)
                    last_reason = executive.reason
                rec = studio.status(now)
                to_window.put(("status", (f"{status_line(executive, cmd)}",
                                          f"{describe(cmd)}   |   {keyboard.speeds_text()}",
                                          summary(link.health, now), rec, studio.mode,
                                          studio.view(now), studio.target)))
                i += 1
        finally:
            print("\nStopping: sending rest frames.")
            writer.always_try()
            try:
                for n in range(END_REST_FRAMES):
                    link.write_cycle(Command(), i + n, 0.0, boot=False)
                    time.sleep(PERIOD_S)
            except BaseException:
                pass
            try:
                logw(f"# done, {i} cycles + {END_REST_FRAMES} rest\n")
            finally:
                driver_done.set()

    # ---- the window
    root = tk.Tk()
    win = LcdWindow(root, f"TALON hub - {args.port}")
    win.status = f"log {log_path.name}"

    bar = tk.Frame(root, bg="#111")
    bar.pack(fill="x", padx=12, pady=(0, 6))
    names = list(routines)
    runnable = [n for n in names if not Executive.check(routines[n]())]
    choice = tk.StringVar(value=runnable[0] if runnable else names[0])
    menu = tk.OptionMenu(bar, choice, *names)
    menu.configure(takefocus=0, width=24, anchor="w")
    for idx, name in enumerate(names):
        why = Executive.check(routines[name]())
        if why:
            menu["menu"].entryconfigure(idx, state="disabled", label=f"{name}  ({why})")
    menu.pack(side="left")
    tk.Button(bar, text="Run", width=8, takefocus=0,
              command=lambda: requests.put(("run", choice.get()))).pack(side="left", padx=6)
    tk.Button(bar, text="Stop", width=8, takefocus=0,
              command=lambda: requests.put(("stop", None))).pack(side="left")
    # Recording row: which buttons work depends on the studio's mode (behaviors/layering.py).
    recbar = tk.Frame(root, bg="#111")
    recbar.pack(fill="x", padx=12, pady=(0, 6))
    rec_buttons = {}
    ENABLED = {"record": ("idle", "recording"), "layer": ("between",), "go": ("touchup",),
               "redo": ("recording",), "play": ("between", "touchup"), "undo": ("between",), "save": ("between",),
               "discard": ("between", "touchup")}
    for kind, text, width in (("record", "Record", 9), ("layer", "Layer", 7), ("go", "Go (Enter)", 10),
                              ("redo", "Redo (R)", 9), ("play", "▶ Play", 7), ("undo", "Undo layer", 10), ("save", "Save", 7),
                              ("discard", "Discard", 8)):
        b = tk.Button(recbar, text=text, width=width, takefocus=0,
                      command=lambda k=kind: requests.put((k, None)))
        b.pack(side="left", padx=(0, 4))
        rec_buttons[kind] = b
    rec_state = tk.Label(root, font=("Consolas", 10, "bold"), fg="#ff8080", bg="#111", anchor="w")
    rec_state.pack(fill="x", padx=12)
    # The layers, one row each, on one time scale. Click a row to redo that layer.
    layer_box = tk.Frame(root, bg="#111")
    layer_box.pack(fill="x", padx=12, pady=(0, 4))
    shown_rows = [None]
    ROW_COLOURS = {"rec": ("#ff8080", "#2a1515"), "picked": ("#ffd27a", "#2a2410"), "": ("#e6e6e6", "#111")}

    def show_layers(rows):
        if rows == shown_rows[0]:
            return
        shown_rows[0] = rows
        for w in layer_box.winfo_children():
            w.destroy()
        for idx, text, state in rows:
            fg, bg = ROW_COLOURS[state]
            row = tk.Label(layer_box, text=text, font=("Consolas", 10), fg=fg, bg=bg, anchor="w",
                           cursor="hand2" if idx is not None else "")
            row.pack(fill="x")
            if idx is not None:
                row.bind("<Button-1>", lambda e, n=idx: requests.put(("select", n)))

    def show_mode(mode, target=None):
        rec_buttons["record"].configure(text="Stop rec" if mode == "recording" else "Record")
        rec_buttons["layer"].configure(text=f"Redo L{target + 1}" if target is not None else "Layer")
        rec_buttons["undo"].configure(text=f"Delete L{target + 1}" if target is not None else "Undo layer")
        for kind, b in rec_buttons.items():
            b.configure(state="normal" if mode in ENABLED[kind] else "disabled")

    def save_dialog(payload):
        steps, start, layers = payload
        from tkinter import simpledialog
        seconds = sum(sec for sec, _ in steps)
        name = simpledialog.askstring(
            "Save recording", f"{layers} layer{'s' if layers != 1 else ''}, {seconds:.1f} s. Name:",
            initialvalue="turn around" if layers == 1 else "", parent=root)
        if not name or not name.strip():
            win.status = "not saved: press Save again, or Discard"
            return
        name = name.strip()
        path = recording.save(name, steps, start=start, layers=layers)
        label = recording.PREFIX + name
        if label not in routines:
            menu["menu"].add_command(label=label, command=tk._setit(choice, label))
        routines[label] = (lambda n=name, s=steps, p=start: recording.replay(n, s, p))
        choice.set(label)
        win.status = f"saved {path.name}"
        print(f"Saved recording '{name}': {layers} layer(s), {seconds:.1f} s -> {path}")
        requests.put(("saved", None))

    show_mode("idle")

    in_charge = tk.Label(root, font=("Consolas", 11, "bold"), fg="#ffd27a", bg="#111", anchor="w")
    in_charge.pack(fill="x", padx=12)
    sending = tk.Label(root, font=("Consolas", 10), fg="#9fd0ff", bg="#111", anchor="w")
    sending.pack(fill="x", padx=12)
    robot = tk.Label(root, font=("Consolas", 10), fg="#cfe8c8", bg="#111", anchor="w")
    robot.pack(fill="x", padx=12, pady=(0, 4))

    # Key help: proven controls bright, the rest grey with why.
    keyhelp = tk.Frame(root, bg="#111")
    keyhelp.pack(fill="x", padx=12, pady=(2, 4))
    for row, c in enumerate(CONTROLS):
        proven = c.name in PROVEN_AXES
        colour = "#e6e6e6" if proven else "#5c5c5c"
        tk.Label(keyhelp, text=c.keys_text, font=("Consolas", 9, "bold"), fg=colour, bg="#111",
                 anchor="w", width=13).grid(row=row % 5, column=(row // 5) * 2, sticky="w")
        tk.Label(keyhelp, text=KEY_HELP[c.name], font=("Consolas", 9),
                 fg=colour, bg="#111", anchor="w", width=24).grid(row=row % 5, column=(row // 5) * 2 + 1, sticky="w")
    tk.Label(root, text="grey = not proven on the radio yet (does nothing)   Shift + top/bottom key: speed\n"
                        "Space: all stop   R: redo the take, or the clicked layer   Enter: Go   close window: quit\n"
                        "keys only count while this window is focused",
             font=("Consolas", 9), fg="#888", bg="#111", anchor="w", justify="left").pack(fill="x", padx=12, pady=(0, 10))

    root.geometry("+20+0")   # top of the screen: the window is tall, keep the key help above the taskbar
    root.update_idletasks()
    window["hwnd"] = int(root.wm_frame(), 16)

    def poll():
        status = None
        while True:
            try:
                kind, val = to_window.get_nowait()
            except queue.Empty:
                break
            if kind == "frame":
                win.on_frame(val)
            elif kind == "save":
                save_dialog(val)
            else:
                status = val
        if status is not None:
            in_charge.configure(text=status[0])
            sending.configure(text=status[1])
            robot.configure(text=status[2])
            rec_state.configure(text=status[3])
            show_mode(status[4], status[6])
            show_layers(status[5])
        win.draw()
        if driver_done.is_set():
            root.destroy()
            return
        root.after(100, poll)

    root.protocol("WM_DELETE_WINDOW", quit_req.set)
    rx = threading.Thread(target=reader, daemon=True)
    th = threading.Thread(target=driver, daemon=True)
    rx.start()
    th.start()
    root.after(100, poll)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        quit_req.set()
        driver_done.wait(3)
        stop_reader.set()
        rx.join(timeout=0.5)
        ser.close()
        log.close()
        print(f"Log: {log_path}")
        print("Laptop stopped sending. The OCU gets the radio back after a short pause.")
