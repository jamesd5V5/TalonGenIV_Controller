"""The fleet hub: several robots on one screen.

    python cli.py fleet                 every robot paired over Bluetooth (OCU-<id>), found by itself
    python cli.py fleet fleet.json      the robots a file names (COM ports, or "sim" for simulated)

    one panel per robot   tick box to select it, its LCD, its link state, who is in charge of it
    All / None            select every robot, or none
    dropdown + Run        start the routine on every selected robot, in the same tick
    Stop                  cancel the selected robots' routines;  Stop all (or Space) cancels every robot's
    Tip                   simulated robots only: lean past the tilt limit, to watch the guard refuse

The fleet hub runs routines; it does not drive by keyboard. For driving and recording one robot,
use the single-robot hub (python cli.py lcd --drive).

Threads: the Tk window is the main thread and never touches a robot. Its buttons go into a queue
that the 110 ms loop reads on its next tick, so one place decides every command, as in the hub.
"""

import queue
import sys
import threading
import time
from datetime import datetime

from behaviors import all_routines
from executive import Executive
from fleet import Fleet, Robot, load_fleet
from functions.health import summary
from link.frame import END_REST_FRAMES, PERIOD_S
from link.port import SIM, find_robots, open_port
from telemetry.common import LOG_DIR

LCD_SCALE = 3          # a third of the single-robot hub's LCD, so several fit side by side
PANELS_PER_ROW = 3
NOTES_SHOWN = 8
STATE_COLOURS = {"linked": "#7dff9a", "OCU has the radio": "#ffd27a"}


def run_fleet(args) -> None:
    import tkinter as tk

    if args.file:
        wanted = load_fleet(args.file)
    else:
        wanted = find_robots()
        if not wanted:
            sys.exit("No paired robots found (Bluetooth devices named OCU-<id>). Pair one in Windows "
                     "Bluetooth settings, or give a file: python cli.py fleet fleet_sim.json")
    robots, ports = [], {}
    for name, port in wanted.items():
        if port != SIM:
            print(f"Connecting to {name} on {port}...")
        try:
            robots.append(Robot(name, open_port(port, args.baud)))
            ports[name] = port
        except Exception as e:          # its OCU is off, out of range, or the port is busy
            print(f"  {name} skipped: {e}")
    if not robots:
        sys.exit("No robot could be reached.")
    real = [name for name, port in ports.items() if port != SIM]
    print("Fleet: " + ", ".join(f"{name} ({port})" for name, port in ports.items()))
    if real and not args.yes:
        input(f"Robots {', '.join(real)}: on blocks, arms clear, someone at each power switch? "
              "Enter to start, Ctrl+C to quit. ")
    fleet = Fleet(robots, all_routines())

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / f"fleet_{datetime.now():%Y%m%d_%H%M%S}.log"
    log = open(log_path, "w", encoding="utf-8")
    log.write(f"# fleet {ports}, started {datetime.now():%Y-%m-%d %H:%M:%S}\n")

    requests: queue.Queue = queue.Queue()    # window -> loop: ("run", routine, names), ("stop", names), ("tip", name)
    to_window: queue.Queue = queue.Queue()   # loop -> window: ("frame", name, line), ("state", name, ...), ("note", text)
    quit_req = threading.Event()
    driver_done = threading.Event()

    def note(t: float, text: str) -> None:
        log.write(f"{t:8.3f} {text}\n")
        log.flush()
        print(f"{t:6.1f} s  {text}")
        to_window.put(("note", text))

    def driver():
        t0 = time.perf_counter()
        i = 0
        try:
            while not quit_req.is_set():
                target = t0 + i * PERIOD_S
                now = time.perf_counter()
                if target > now:
                    time.sleep(target - now)
                now = time.perf_counter()
                t = now - t0

                # 1. What the window asked for.
                while True:
                    try:
                        kind, *what = requests.get_nowait()
                    except queue.Empty:
                        break
                    if kind == "run":
                        routine, names = what
                        for text in fleet.run(routine, names, now):
                            note(t, text)
                    elif kind == "stop":
                        fleet.stop(what[0])
                    elif kind == "tip":
                        fleet.robots[what[0]].port.tip()

                # 2. Every robot: read, decide, write one packet cycle.
                for text in fleet.step(i, t, now):
                    note(t, text)
                for name, robot in fleet.robots.items():
                    for line in robot.frames:
                        to_window.put(("frame", name, line))
                    to_window.put(("state", name, robot.state(now), robot.executive.in_charge(),
                                   summary(robot.health, now)))
                i += 1
        finally:
            print("\nStopping: sending rest frames to every robot.")
            try:
                for n in range(END_REST_FRAMES):
                    for robot in fleet.robots.values():
                        robot.rest(i + n)
                    time.sleep(PERIOD_S)
            finally:
                driver_done.set()

    # ---- the window
    root = tk.Tk()
    root.title("TALON fleet")
    root.configure(bg="#111")
    grid = tk.Frame(root, bg="#111")
    grid.pack(padx=6, pady=6)

    selected, lcds, state_labels, charge_labels, line_labels = {}, {}, {}, {}, {}
    for idx, (name, port) in enumerate(ports.items()):
        panel = tk.Frame(grid, bg="#111", highlightthickness=1, highlightbackground="#333")
        panel.grid(row=idx // PANELS_PER_ROW, column=idx % PANELS_PER_ROW, padx=4, pady=4, sticky="n")
        selected[name] = tk.BooleanVar(value=True)
        head = tk.Frame(panel, bg="#111")
        head.pack(fill="x", padx=8, pady=(6, 0))
        tk.Checkbutton(head, text=f"{name}   ({port})", variable=selected[name], font=("Consolas", 12, "bold"),
                       fg="#e6e6e6", bg="#111", selectcolor="#333", activebackground="#111",
                       takefocus=0).pack(side="left")
        if port == SIM:
            tk.Button(head, text="Tip", width=5, takefocus=0,
                      command=lambda n=name: requests.put(("tip", n))).pack(side="right")
        lcds[name] = lcd = _lcd(panel)
        state_labels[name] = tk.Label(panel, font=("Consolas", 10, "bold"), bg="#111", anchor="w")
        charge_labels[name] = tk.Label(panel, font=("Consolas", 9), fg="#ffd27a", bg="#111", anchor="w")
        line_labels[name] = tk.Label(panel, font=("Consolas", 8), fg="#cfe8c8", bg="#111", anchor="w",
                                     justify="left", wraplength=lcd.img.width())
        for label in (state_labels[name], charge_labels[name], line_labels[name]):
            label.pack(fill="x", padx=8)

    def chosen() -> list[str]:
        return [name for name, var in selected.items() if var.get()]

    def select_all(value: bool) -> None:
        for var in selected.values():
            var.set(value)

    bar = tk.Frame(root, bg="#111")
    bar.pack(fill="x", padx=12, pady=(0, 6))
    tk.Button(bar, text="All", width=5, takefocus=0, command=lambda: select_all(True)).pack(side="left")
    tk.Button(bar, text="None", width=5, takefocus=0, command=lambda: select_all(False)).pack(side="left", padx=(4, 12))
    names = list(fleet.routines)
    runnable = [n for n in names if not Executive.check(fleet.routines[n]())]
    choice = tk.StringVar(value=runnable[0] if runnable else names[0])
    menu = tk.OptionMenu(bar, choice, *names)
    menu.configure(takefocus=0, width=24, anchor="w")
    for idx, name in enumerate(names):
        why = Executive.check(fleet.routines[name]())
        if why:
            menu["menu"].entryconfigure(idx, state="disabled", label=f"{name}  ({why})")
    menu.pack(side="left")
    tk.Button(bar, text="Run", width=8, takefocus=0,
              command=lambda: requests.put(("run", choice.get(), chosen()))).pack(side="left", padx=6)
    tk.Button(bar, text="Stop", width=8, takefocus=0,
              command=lambda: requests.put(("stop", chosen()))).pack(side="left")
    stop_all = lambda *_: requests.put(("stop", list(fleet.robots)))
    tk.Button(bar, text="Stop all", width=8, takefocus=0, command=stop_all).pack(side="left", padx=6)
    root.bind("<space>", stop_all)

    notes_label = tk.Label(root, font=("Consolas", 9), fg="#bbb", bg="#111", anchor="w", justify="left")
    notes_label.pack(fill="x", padx=12, pady=(0, 10))
    recent = [f"log {log_path.name}"]

    def poll():
        while True:
            try:
                kind, *val = to_window.get_nowait()
            except queue.Empty:
                break
            if kind == "frame":
                lcds[val[0]].on_frame(val[1])
            elif kind == "note":
                recent.append(val[0])
                del recent[:-NOTES_SHOWN]
            else:
                name, state, in_charge, line = val
                state_labels[name].configure(text=state, fg=STATE_COLOURS.get(state, "#ff8080"))
                charge_labels[name].configure(text=f"in charge: {in_charge}")
                line_labels[name].configure(text=line)
        for lcd in lcds.values():
            lcd.draw()
        notes_label.configure(text="\n".join(recent))
        if driver_done.is_set():
            root.destroy()
            return
        root.after(100, poll)

    root.protocol("WM_DELETE_WINDOW", quit_req.set)
    th = threading.Thread(target=driver, daemon=True)
    th.start()
    root.after(100, poll)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        quit_req.set()
        driver_done.wait(3)
        for robot in fleet.robots.values():
            robot.port.close()
        log.close()
        print(f"Log: {log_path}")
        print("Laptop stopped sending. Each OCU gets its radio back after a short pause.")


def _lcd(panel):
    from telemetry.lcd_view import LcdWindow
    lcd = LcdWindow(panel, scale=LCD_SCALE)
    lcd.info.pack_forget()      # the panel shows its own shorter readout
    return lcd
