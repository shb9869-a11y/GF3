"""Robot Hospital desktop app (Windows / macOS, tkinter).

Runs hospital commands from buttons and shows the output in the window. The real work is done by `python -m hospital ...`.
Run: python -m hospital.gui   (the install scripts create a desktop icon)
"""
from __future__ import annotations

import os
import queue
import subprocess
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

from .profiles import load_all, load_robots, motor_plan

HERE = Path(__file__).resolve().parent.parent
PROFILES_DIR = HERE / "profiles"
AUTO_PORT = "auto-detect"


def list_ports() -> list[str]:
    try:
        from serial.tools import list_ports as lp
    except Exception:
        return []
    out = []
    for p in lp.comports():
        desc = f"{p.description or ''} {p.manufacturer or ''} {p.product or ''}".lower()
        name = p.device
        if sys.platform == "darwin" and name.startswith("/dev/tty."):
            name = name.replace("/dev/tty.", "/dev/cu.")  # on macOS the cu device must be used
        score = 0 if ("fdcanusb" in desc or "mjbots" in desc) else 1
        out.append((score, name))
    return [n for _, n in sorted(set(out))]


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Robot Hospital — moteus setup")
        self.geometry("980x720")
        self.minsize(820, 560)
        self.proc: subprocess.Popen | None = None
        self.q: queue.Queue[str] = queue.Queue()
        self.robots = load_robots(PROFILES_DIR)
        self.profs = load_all(PROFILES_DIR)
        self._build()
        self._refresh_ports()
        self._on_motor_change()
        self.after(50, self._pump)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---- layout -----------------------------------------------------------
    def _build(self):
        pad = {"padx": 6, "pady": 4}
        top = ttk.Frame(self)
        top.pack(fill="x", **pad)

        # connection
        f = ttk.LabelFrame(top, text="1. Connection")
        f.pack(side="left", fill="y", padx=4)
        ttk.Label(f, text="CAN adapter port").grid(row=0, column=0, sticky="w", **pad)
        self.port = tk.StringVar(value=AUTO_PORT)
        self.port_box = ttk.Combobox(f, textvariable=self.port, width=24)
        self.port_box.grid(row=1, column=0, **pad)
        ttk.Button(f, text="Rescan ports", command=self._refresh_ports).grid(row=2, column=0, sticky="ew", **pad)
        ttk.Button(f, text="Show connected motors (diag)", command=self.do_diag).grid(row=3, column=0, sticky="ew", **pad)

        # motor
        f = ttk.LabelFrame(top, text="2. Motor")
        f.pack(side="left", fill="y", padx=4)
        self.mode = tk.StringVar(value="robot")
        robots = list(self.robots) or ["gf3"]
        ttk.Radiobutton(f, text="Robot map", variable=self.mode, value="robot",
                        command=self._on_motor_change).grid(row=0, column=0, sticky="w", **pad)
        self.robot = tk.StringVar(value="gf3" if "gf3" in robots else robots[0])
        ttk.Combobox(f, textvariable=self.robot, values=robots, width=8, state="readonly").grid(row=0, column=1, **pad)
        ttk.Label(f, text="Motor number").grid(row=0, column=2, **pad)
        self.motor = tk.IntVar(value=1)
        sp = ttk.Spinbox(f, from_=1, to=14, textvariable=self.motor, width=5, command=self._on_motor_change)
        sp.grid(row=0, column=3, **pad)
        sp.bind("<KeyRelease>", lambda e: self._on_motor_change())

        ttk.Radiobutton(f, text="Direct (Aha etc.)", variable=self.mode, value="direct",
                        command=self._on_motor_change).grid(row=1, column=0, sticky="w", **pad)
        ttk.Label(f, text="CAN id").grid(row=1, column=2, **pad)
        self.can_id = tk.IntVar(value=1)
        ttk.Spinbox(f, from_=1, to=127, textvariable=self.can_id, width=5).grid(row=1, column=3, **pad)

        ttk.Label(f, text="Profile").grid(row=2, column=0, sticky="w", **pad)
        self.profile = tk.StringVar()
        self.profile_box = ttk.Combobox(f, textvariable=self.profile, values=list(self.profs), width=26,
                                        state="readonly")
        self.profile_box.grid(row=2, column=1, columnspan=3, sticky="w", **pad)
        ttk.Label(f, text="Location note").grid(row=3, column=0, sticky="w", **pad)
        self.where = tk.StringVar()
        ttk.Entry(f, textvariable=self.where, width=28).grid(row=3, column=1, columnspan=3, sticky="w", **pad)
        self.plan_label = ttk.Label(f, text="", foreground="#555")
        self.plan_label.grid(row=4, column=0, columnspan=4, sticky="w", **pad)

        # options
        f = ttk.LabelFrame(top, text="3. Options")
        f.pack(side="left", fill="y", padx=4)
        self.factory = tk.BooleanVar(value=True)
        self.keep_fw = tk.BooleanVar(value=False)
        self.no_move = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="Factory reset first", variable=self.factory).pack(anchor="w", **pad)
        ttk.Checkbutton(f, text="Keep current firmware", variable=self.keep_fw).pack(anchor="w", **pad)
        ttk.Checkbutton(f, text="Skip final drive test", variable=self.no_move).pack(anchor="w", **pad)

        # buttons
        b = ttk.Frame(self)
        b.pack(fill="x", **pad)
        self.btn_setup = ttk.Button(b, text="▶ Start setup (firmware → config → calibration)", command=self.do_setup)
        self.btn_setup.pack(side="left", padx=4)
        ttk.Button(b, text="Verify", command=self.do_verify).pack(side="left", padx=4)
        ttk.Button(b, text="Fix ID", command=self.do_fixid).pack(side="left", padx=4)
        ttk.Button(b, text="tview (this motor)", command=self.do_tview).pack(side="left", padx=4)
        ttk.Button(b, text="tview (all motors)", command=lambda: self.do_tview(all_motors=True)).pack(side="left", padx=4)
        ttk.Button(b, text="Show map", command=self.do_map).pack(side="left", padx=4)
        ttk.Button(b, text="Manual", command=self.do_manual).pack(side="left", padx=4)
        self.btn_stop = ttk.Button(b, text="■ Stop", command=self.do_stop, state="disabled")
        self.btn_stop.pack(side="right", padx=4)
        ttk.Button(b, text="Clear", command=lambda: self.log.delete("1.0", "end")).pack(side="right", padx=4)

        self.log = ScrolledText(self, wrap="word", font=("Consolas" if os.name == "nt" else "Menlo", 11))
        self.log.pack(fill="both", expand=True, **pad)
        self.status = ttk.Label(self, text="Ready", anchor="w")
        self.status.pack(fill="x", padx=8, pady=(0, 6))
        self._say("Robot Hospital. Connect only one motor, and calibrate it detached from the robot (no load).\n")

    # ---- state ------------------------------------------------------------
    def _refresh_ports(self):
        ports = list_ports()
        self.port_box["values"] = [AUTO_PORT] + ports
        if self.port.get() == AUTO_PORT and ports:
            self.port.set(ports[0])
        self._say(f"Ports: {', '.join(ports) or 'none found (check the USB connection)'}\n")

    def _target_id(self) -> int:
        return self.motor.get() if self.mode.get() == "robot" else self.can_id.get()

    def _on_motor_change(self):
        if self.mode.get() != "robot":
            self.plan_label["text"] = "Direct: choose the CAN id and profile"
            return
        try:
            plan = motor_plan(self.robots, self.robot.get(), int(self.motor.get()))
        except (KeyError, ValueError, tk.TclError) as e:
            self.plan_label["text"] = str(e)
            return
        choices = plan.get("choices") or [plan["profile"]]
        self.profile_box["values"] = choices
        if self.profile.get() not in choices:
            self.profile.set(choices[0])
        self.plan_label["text"] = f"{plan['robot_label']}  layers {plan['layers'] or '-'}"

    def _transport(self) -> list[str]:
        if os.environ.get("HOSPITAL_SIM"):
            return ["--sim"]          # practise without hardware
        p = self.port.get().strip()
        return [] if not p or p == AUTO_PORT else ["--fdcanusb", p]

    # ---- running ----------------------------------------------------------
    def _run(self, args: list[str], title: str):
        if self.proc and self.proc.poll() is None:
            messagebox.showwarning("Busy", "Wait for the current job to finish or press 'Stop'.")
            return
        cmd = [sys.executable, "-u", "-m", "hospital", *self._transport(), *args]
        self._say(f"\n━━ {title}\n$ {' '.join(cmd[3:])}\n")
        env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1")
        kw = {}
        if os.name == "nt":
            kw["creationflags"] = subprocess.CREATE_NO_WINDOW
        self.proc = subprocess.Popen(cmd, cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, env=env, **kw)
        self.btn_stop["state"] = "normal"
        self.status["text"] = f"Running: {title}"
        threading.Thread(target=self._reader, args=(self.proc, title), daemon=True).start()

    def _reader(self, proc, title):
        for raw in iter(proc.stdout.readline, b""):
            self.q.put(raw.decode("utf-8", "replace"))
        rc = proc.wait()
        self.q.put(f"\n{'✅' if rc == 0 else '❌'} {title} finished (code {rc})\n")
        self.q.put("\0done")

    def _pump(self):
        try:
            while True:
                line = self.q.get_nowait()
                if line == "\0done":
                    self.btn_stop["state"] = "disabled"
                    self.status["text"] = "Ready"
                    continue
                self._say(line)
        except queue.Empty:
            pass
        self.after(50, self._pump)

    def _say(self, text: str):
        self.log.insert("end", text)
        self.log.see("end")

    # ---- buttons ----------------------------------------------------------
    def do_diag(self):
        self._run(["diag", "--ids", "1-14"], "Show connected motors")

    def do_map(self):
        self._run(["map", self.robot.get()], "Show map")

    def do_setup(self):
        tid = self._target_id()
        prof = self.profile.get()
        if not prof:
            messagebox.showwarning("Profile", "Choose a profile.")
            return
        if not messagebox.askokcancel(
                "Start setup",
                f"Set up motor id {tid} with {prof}.\n\n"
                "• Is only this one motor connected?\n"
                "• Is it detached from the robot (no load)? The motor turns during calibration.\n"
                + ("• All settings are reset (conf default) first.\n" if self.factory.get() else "")):
            return
        if self.mode.get() == "robot":
            args = ["setup", "--robot", self.robot.get(), "--motor", str(tid), "--profile", prof]
        else:
            args = ["setup", "--id", str(tid), "--profile", prof]
        if self.where.get().strip():
            args += ["--where", self.where.get().strip()]
        if self.factory.get():
            args.append("--factory-reset")
        if self.keep_fw.get():
            args.append("--keep-firmware")
        if self.no_move.get():
            args.append("--no-move")
        args.append("--yes")
        self._run(args, f"Setup id {tid}")

    def do_verify(self):
        tid = self._target_id()
        args = ["verify", "--id", str(tid), "--profile", self.profile.get()]
        if self.mode.get() == "robot":
            try:
                for layer in motor_plan(self.robots, self.robot.get(), tid)["layers"]:
                    args += ["--layer", layer]
            except KeyError:
                pass
        self._run(args, f"Verify id {tid}")

    def do_fixid(self):
        tid = self._target_id()
        if messagebox.askokcancel("Fix ID", f"Find the one motor on the bus, change its id to {tid} and save.\n"
                                                 "Only one motor may be connected."):
            self._run(["fixid", "--id", str(tid)], f"ID → {tid}")

    def do_tview(self, all_motors: bool = False):
        if self.proc and self.proc.poll() is None:
            messagebox.showwarning("Busy", "Open tview after the hospital job has finished (they share the port).")
            return
        cmd = [sys.executable, "-m", "moteus_gui.tview", *self._transport()]
        if not all_motors:
            cmd += ["--target", str(self._target_id())]   # without --target tview finds every motor on the bus
        kw = {"creationflags": subprocess.CREATE_NO_WINDOW} if os.name == "nt" else {}
        try:
            subprocess.Popen(cmd, cwd=HERE, **kw)
            self._say(f"\nOpening tview: {' '.join(cmd[2:])}\n(close tview before running setup again in this app)\n")
        except Exception as e:
            messagebox.showerror("tview", f"could not open tview: {e}\npip install moteus-gui")

    def do_manual(self):
        path = HERE / "MANUAL.md"
        try:
            if os.name == "nt":
                os.startfile(path)  # noqa: S606
            elif sys.platform == "darwin":
                subprocess.Popen(["open", str(path)])
            else:
                subprocess.Popen(["xdg-open", str(path)])
        except Exception as e:
            messagebox.showinfo("Manual", f"{path}\n({e})")

    def do_stop(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            self._say("\n■ stop requested\n")

    def _on_close(self):
        if self.proc and self.proc.poll() is None:
            if not messagebox.askokcancel("Quit", "A job is still running. Stop it and close?"):
                return
            self.proc.terminate()
        self.destroy()


def main():
    App().mainloop()


if __name__ == "__main__":
    main()
