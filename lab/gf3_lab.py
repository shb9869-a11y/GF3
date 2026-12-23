"""GF3 Lab — one window for everything: motor setup (Robot Hospital), control experiments (GF3 Control),
tview, Teensy firmware upload, and an environment check / repair.

Started from the desktop icon that the installer creates. Runs with the lab virtual environment (lab/.venv).
"""
from __future__ import annotations

import importlib.util
import os
import queue
import subprocess
import sys
import threading
import tkinter as tk
import webbrowser
from pathlib import Path
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

LAB = Path(__file__).resolve().parent
GF3 = LAB.parent
HOSP = LAB / "robot-hospital"
BT3D = LAB / "BodyTracker3D"
REQ = LAB / "requirements-lab.txt"
PY = sys.executable
WIN = os.name == "nt"
NO_WINDOW = {"creationflags": subprocess.CREATE_NO_WINDOW} if WIN else {}

# (import name, pip name, needed for, required?)
PACKAGES = [
    ("moteus", "moteus", "motor communication", True),
    ("moteus_gui", "moteus-gui", "tview", True),
    ("serial", "pyserial", "Teensy / fdcanusb ports", True),
    ("yaml", "pyyaml", "Robot Hospital", True),
    ("numpy", "numpy", "control program", True),
    ("matplotlib", "matplotlib", "simulator", True),
    ("cv2", "opencv-python", "camera view", True),
    ("websockets", "websockets", "BodyTracker3D link", True),
    ("hospital", "-e robot-hospital", "Robot Hospital", True),
    ("mediapipe", "mediapipe", "Webcam camera source (optional)", False),
]


def bt3d_python() -> Path:
    return BT3D / ".venv" / ("Scripts/python.exe" if WIN else "bin/python")


def has(mod: str) -> bool:
    try:
        return importlib.util.find_spec(mod) is not None
    except Exception:
        return False


def list_ports() -> list[tuple[str, str]]:
    try:
        from serial.tools import list_ports as lp
    except Exception:
        return []
    out = []
    for p in lp.comports():
        desc = f"{p.description or ''} {p.manufacturer or ''} {p.product or ''}".strip()
        name = p.device
        if sys.platform == "darwin" and name.startswith("/dev/tty."):
            name = name.replace("/dev/tty.", "/dev/cu.")
        low = desc.lower()
        kind = ("CAN adapter (fdcanusb)" if ("fdcanusb" in low or "mjbots" in low)
                else "Teensy" if ("teensy" in low or "pjrc" in low or (p.vid == 0x16C0))
                else desc or "serial port")
        out.append((name, kind))
    return sorted(set(out))


class Lab(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("GF3 Lab")
        self.geometry("900x700")
        self.minsize(760, 560)
        self.q: queue.Queue[str] = queue.Queue()
        self.job: subprocess.Popen | None = None
        self._build()
        self.refresh()
        self.after(60, self._pump)

    # ---- layout -----------------------------------------------------------
    def _build(self):
        style = ttk.Style(self)
        style.configure("Big.TButton", font=("TkDefaultFont", 13, "bold"), padding=10)
        pad = {"padx": 8, "pady": 5}

        head = ttk.Frame(self)
        head.pack(fill="x", **pad)
        ttk.Label(head, text="GF3 Lab", font=("TkDefaultFont", 18, "bold")).pack(side="left")
        ttk.Label(head, text="  motor setup · control experiments", foreground="#666").pack(side="left")
        ttk.Button(head, text="Refresh", command=self.refresh).pack(side="right")

        main = ttk.Frame(self)
        main.pack(fill="x", **pad)

        # big buttons
        b = ttk.LabelFrame(main, text="Start")
        b.pack(side="left", fill="y", padx=(0, 8))
        ttk.Button(b, text="① Motor setup\n    (Robot Hospital)", style="Big.TButton",
                   command=self.open_hospital).pack(fill="x", **pad)
        ttk.Button(b, text="② Control experiment\n    (GF3 Control)", style="Big.TButton",
                   command=self.open_control).pack(fill="x", **pad)
        row = ttk.Frame(b)
        row.pack(fill="x", **pad)
        ttk.Button(row, text="tview (all motors)", command=self.open_tview).pack(side="left", expand=True, fill="x")
        ttk.Button(row, text="Upload Teensy firmware", command=self.upload_teensy).pack(side="left", expand=True,
                                                                                     fill="x", padx=(6, 0))

        # status
        s = ttk.LabelFrame(main, text="Status")
        s.pack(side="left", fill="both", expand=True)
        self.env_text = tk.Text(s, height=18, width=52, relief="flat", font=("TkFixedFont", 10))
        self.env_text.pack(fill="both", expand=True, padx=6, pady=4)
        self.env_text.tag_configure("ok", foreground="#1a7f37")
        self.env_text.tag_configure("bad", foreground="#c62828")
        self.env_text.tag_configure("dim", foreground="#777")
        r = ttk.Frame(s)
        r.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Label(r, text="tview port").pack(side="left")
        self.port = tk.StringVar()
        self.port_box = ttk.Combobox(r, textvariable=self.port, width=26)
        self.port_box.pack(side="left", padx=4)
        ttk.Button(r, text="Check / repair environment", command=self.repair).pack(side="right")

        # help + log
        h = ttk.Frame(self)
        h.pack(fill="x", padx=8)
        ttk.Button(h, text="How to use (README)", command=lambda: self._open_file(LAB / "README.md")).pack(side="left")
        ttk.Button(h, text="Work log", command=lambda: self._open_file(GF3 / "WORKLOG_261210_shb.md")).pack(side="left", padx=6)
        self.stop_btn = ttk.Button(h, text="■ Stop job", command=self.stop_job, state="disabled")
        self.stop_btn.pack(side="right")
        self.log = ScrolledText(self, wrap="word", height=12, font=("Consolas" if WIN else "Menlo", 10))
        self.log.pack(fill="both", expand=True, **pad)
        self.say("Welcome. ① sets up motors one by one. ② runs the robot. Everything you need is in this window.\n")

    # ---- status -----------------------------------------------------------
    def refresh(self):
        t = self.env_text
        t.configure(state="normal")
        t.delete("1.0", "end")
        t.insert("end", f"Python {sys.version.split()[0]}  ({PY})\n", "dim")
        for mod, _pip, use, required in PACKAGES:
            ok = has(mod)
            mark = "✔" if ok else ("✘" if required else "–")
            t.insert("end", f" {mark} {mod:<11}", "ok" if ok else ("bad" if required else "dim"))
            t.insert("end", f" {use}\n", "dim")
        ok = bt3d_python().exists()
        t.insert("end", f" {'✔' if ok else '✘'} BodyTracker3D", "ok" if ok else "bad")
        t.insert("end", "  camera tracking environment\n", "dim")
        ports = list_ports()
        t.insert("end", "\nUSB ports:\n", "dim")
        if not ports:
            t.insert("end", "  none — plug in the CAN adapter / Teensy\n", "bad")
        for name, kind in ports:
            t.insert("end", f"  {name:<16} {kind}\n")
        t.configure(state="disabled")
        names = [n for n, _ in ports]
        self.port_box["values"] = names
        fd = [n for n, k in ports if "fdcanusb" in k]
        if fd and not self.port.get():
            self.port.set(fd[0])

    def missing(self) -> list[tuple[str, str]]:
        return [(m, p) for m, p, _u, req in PACKAGES if req and not has(m)]

    # ---- jobs -------------------------------------------------------------
    def say(self, text: str):
        self.log.insert("end", text)
        self.log.see("end")

    def _pump(self):
        try:
            while True:
                line = self.q.get_nowait()
                if line == "\0done":
                    self.stop_btn["state"] = "disabled"
                    self.refresh()
                    continue
                self.say(line)
        except queue.Empty:
            pass
        self.after(60, self._pump)

    def run_job(self, cmds: list[list[str]], title: str, cwd: Path = LAB):
        if self.job and self.job.poll() is None:
            messagebox.showwarning("Busy", "Another job is still running. Wait for it or press 'Stop job'.")
            return
        self.say(f"\n━━ {title}\n")
        self.stop_btn["state"] = "normal"

        def worker():
            for cmd in cmds:
                self.q.put("$ " + " ".join(str(c) for c in cmd) + "\n")
                env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1")
                try:
                    self.job = subprocess.Popen([str(c) for c in cmd], cwd=cwd, stdout=subprocess.PIPE,
                                                stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                                env=env, **NO_WINDOW)
                except Exception as e:
                    self.q.put(f"❌ could not start: {e}\n")
                    break
                for raw in iter(self.job.stdout.readline, b""):
                    self.q.put(raw.decode("utf-8", "replace"))
                rc = self.job.wait()
                if rc != 0:
                    self.q.put(f"❌ {title} failed (code {rc})\n")
                    break
            else:
                self.q.put(f"✅ {title} finished\n")
            self.q.put("\0done")

        threading.Thread(target=worker, daemon=True).start()

    def stop_job(self):
        if self.job and self.job.poll() is None:
            self.job.terminate()
            self.say("\n■ stop requested\n")

    def launch(self, cmd: list, cwd: Path, env_extra: dict | None = None, name: str = ""):
        env = dict(os.environ, PYTHONIOENCODING="utf-8", **(env_extra or {}))
        try:
            subprocess.Popen([str(c) for c in cmd], cwd=cwd, env=env)
            self.say(f"\n▶ opened {name}\n")
        except Exception as e:
            messagebox.showerror(name, f"Could not open {name}:\n{e}")

    def _need(self, mods: list[str]) -> bool:
        miss = [m for m in mods if not has(m)]
        if miss:
            if messagebox.askyesno("Missing parts", f"Not installed yet: {', '.join(miss)}\n\nRepair the environment now?"):
                self.repair()
            return False
        return True

    # ---- buttons ----------------------------------------------------------
    def open_hospital(self):
        if self._need(["hospital", "moteus", "yaml", "serial"]):
            self.launch([PY, "-m", "hospital.gui"], HOSP, name="Robot Hospital")

    def open_control(self):
        if not self._need(["numpy", "matplotlib", "serial", "cv2", "websockets"]):
            return
        if not bt3d_python().exists():
            self.say("⚠️ BodyTracker3D environment missing — camera tracking will not work until "
                     "'Check / repair environment' sets it up. Sliders and the simulator still work.\n")
        self.launch([PY, "usb_control_gui.py"], GF3 / "Host", {"BODYTRACKER3D_DIR": str(BT3D)}, "GF3 Control")

    def open_tview(self):
        if not self._need(["moteus_gui"]):
            return
        cmd = [PY, "-m", "moteus_gui.tview"]
        if self.port.get().strip():
            cmd += ["--fdcanusb", self.port.get().strip()]
        self.launch(cmd, LAB, name="tview")

    def upload_teensy(self):
        if not messagebox.askokcancel(
                "Upload Teensy firmware",
                "Compile the GF3 firmware and upload it to the Teensy.\n\n"
                "• Connect the Teensy by USB and close the GF3 Control program (it uses the same port).\n"
                "• The first time, PlatformIO downloads its tools (several minutes)."):
            return
        cmds = []
        if not has("platformio"):
            cmds.append([PY, "-m", "pip", "install", "platformio"])
        cmds.append([PY, "-m", "platformio", "run", "-t", "upload"])
        self.run_job(cmds, "Teensy firmware upload", cwd=GF3)

    def repair(self):
        cmds = [[PY, "-m", "pip", "install", "-r", str(REQ)],
                [PY, "-m", "pip", "install", "-e", str(HOSP)]]
        bt3d_ok = bt3d_python().exists()
        if not bt3d_ok:
            base = self._python312()
            if base:
                cmds.append([*base, "-m", "venv", str(BT3D / ".venv")])
                bt3d_ok = True
            else:
                self.say("⚠️ Python 3.12 not found for BodyTracker3D — run the installer again.\n")
        if bt3d_ok:
            cmds.append([str(bt3d_python()), "-m", "pip", "install", "-r", str(BT3D / "requirements.txt")])
        self.run_job(cmds, "Check / repair environment (a few minutes)")

    @staticmethod
    def _python312() -> list[str] | None:
        if sys.version_info[:2] == (3, 12):
            base = getattr(sys, "_base_executable", None) or sys.executable
            return [base]
        for cand in (["py", "-3.12"], ["python3.12"]):
            try:
                if subprocess.run(cand + ["--version"], capture_output=True, **NO_WINDOW).returncode == 0:
                    return cand
            except Exception:
                pass
        return None

    def _open_file(self, path: Path):
        if not path.exists():
            messagebox.showinfo("Not found", str(path))
            return
        if WIN:
            os.startfile(path)  # noqa: S606
        elif sys.platform == "darwin":
            subprocess.Popen(["open", str(path)])
        else:
            webbrowser.open(path.as_uri())


def main():
    Lab().mainloop()


if __name__ == "__main__":
    main()
