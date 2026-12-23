"""Motion recording and take editing for the GF3 control program.

A *take* records, 20 times per second:
  - the commanded pose of both arms (what was sent to the robot),
  - the actual pose from the robot's encoders (when the robot is connected),
  - the camera image (with the tracking overlay).
The simulator view is drawn from the recorded poses, so it always matches the data.

Takes live in Host/takes/<name>/ :
  take.json      {"name", "fps", "created", "frames": [{"cmd": {...}, "act": {...}|null, "cam": "cam/000001.jpg"|null}]}
  cam/*.jpg      camera images
  <name>.mp4     exported video (camera | simulator), made with "Export video"

The Take Editor (open with "Takes") can rename / delete / duplicate takes, scrub through frames,
select a range (In / Out), cut / copy / delete / paste frames (also between takes), undo, save,
preview, play the take on the robot (safely: slow move to the first frame, safety limits apply)
and export a video.
"""
from __future__ import annotations

import copy
import datetime as _dt
import json
import os
import re
import shutil
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, simpledialog, ttk

import numpy as np

try:
    import cv2
except Exception:  # pragma: no cover - camera features need cv2
    cv2 = None

try:
    from PIL import Image, ImageTk
except Exception:  # pragma: no cover
    Image = ImageTk = None

HOST = Path(__file__).resolve().parent
TAKES_DIR = HOST / "takes"
FPS = 20
CAM_WIDTH = 640           # stored camera image width (px)
JOINTS = ["z", "sh_x", "sh_y", "el_x", "el_y", "w"]
JOINT_LABELS = {"z": "M1", "sh_x": "Sh X", "sh_y": "Sh Y", "el_x": "El X", "el_y": "El Y", "w": "Wrist"}
SLIDER_KEY = {"z": "m1_pos_deg", "sh_x": "sh_x_deg", "sh_y": "sh_y_deg",
              "el_x": "el_x_deg", "el_y": "el_y_deg", "w": "m6_pos_deg"}
PREFIX = {"L": "", "R": "r_"}
RAMP_DEG_PER_S = 30.0      # playback: move to the first frame no faster than this
SAFE_NAME = re.compile(r"[^0-9A-Za-z가-힣 ._-]+")


def safe_name(name: str) -> str:
    name = SAFE_NAME.sub("_", name.strip()).strip(" .")
    return name or _dt.datetime.now().strftime("take_%Y%m%d_%H%M%S")


# ---------------------------------------------------------------------------
# data
class Take:
    def __init__(self, folder: Path, name: str, fps: int = FPS, frames=None, created: str | None = None):
        self.folder = Path(folder)
        self.name = name
        self.fps = fps
        self.frames = frames or []
        self.created = created or _dt.datetime.now().isoformat(timespec="seconds")

    @property
    def duration(self) -> float:
        return len(self.frames) / float(self.fps)

    @classmethod
    def load(cls, folder: Path) -> "Take":
        data = json.loads((Path(folder) / "take.json").read_text(encoding="utf-8"))
        frames = data.get("frames", [])
        for f in frames:   # store absolute camera paths in memory (works across takes when pasting)
            if f.get("cam"):
                f["cam"] = str((Path(folder) / f["cam"]).resolve())
        return cls(folder, data.get("name", Path(folder).name), data.get("fps", FPS), frames, data.get("created"))

    def save(self) -> None:
        """Write take.json. Camera images from other takes are copied in; unused images are removed."""
        cam_dir = self.folder / "cam"
        cam_dir.mkdir(parents=True, exist_ok=True)
        out_frames, used = [], set()
        counter = 0
        for f in self.frames:
            g = {"cmd": f.get("cmd"), "act": f.get("act"), "cam": None}
            src = f.get("cam")
            if src:
                p = Path(src)
                if p.parent.resolve() != cam_dir.resolve():
                    # image from another take (pasted): copy it into this take
                    counter += 1
                    while (cam_dir / f"p{counter:06d}.jpg").exists():
                        counter += 1
                    dst = cam_dir / f"p{counter:06d}.jpg"
                    if p.exists():
                        shutil.copyfile(p, dst)
                    p = dst
                    f["cam"] = str(p.resolve())
                used.add(p.name)
                g["cam"] = f"cam/{p.name}"
            out_frames.append(g)
        for p in cam_dir.glob("*.jpg"):
            if p.name not in used:
                try:
                    p.unlink()
                except OSError:
                    pass
        data = {"name": self.name, "fps": self.fps, "created": self.created, "frames": out_frames}
        tmp = self.folder / "take.json.tmp"
        tmp.write_text(json.dumps(data), encoding="utf-8")
        os.replace(tmp, self.folder / "take.json")


def list_takes() -> list[Path]:
    if not TAKES_DIR.exists():
        return []
    return sorted([p for p in TAKES_DIR.iterdir() if (p / "take.json").exists()],
                  key=lambda p: p.stat().st_mtime, reverse=True)


# ---------------------------------------------------------------------------
# recorder
class MotionRecorder:
    """Records frames at FPS while running. Feed camera images with feed_camera()."""

    def __init__(self, root, get_cmd, get_act):
        self.root = root
        self.get_cmd = get_cmd        # -> {"L": {joint: deg}, "R": {...}}
        self.get_act = get_act        # -> same or None
        self.recording = False
        self._latest_cam = None
        self._lock = threading.Lock()
        self.take: Take | None = None
        self._t0 = 0.0
        self._n = 0

    def feed_camera(self, frame) -> None:
        """Called from the camera thread with the BGR image (overlay included)."""
        if not self.recording or frame is None:
            return
        with self._lock:
            self._latest_cam = frame

    def start(self) -> None:
        if self.recording:
            return
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        folder = TAKES_DIR / f"_recording_{stamp}"
        (folder / "cam").mkdir(parents=True, exist_ok=True)
        self.take = Take(folder, f"take_{stamp}")
        self.recording = True
        self._latest_cam = None
        self._t0 = time.time()
        self._n = 0
        self._tick()

    def elapsed(self) -> float:
        return time.time() - self._t0 if self.recording else 0.0

    def _tick(self) -> None:
        if not self.recording:
            return
        self._n += 1
        try:
            cmd = copy.deepcopy(self.get_cmd())
            act = self.get_act()
            act = copy.deepcopy(act) if act else None
        except Exception:
            cmd, act = None, None
        cam_rel = None
        with self._lock:
            img = self._latest_cam
            self._latest_cam = None      # only store a new image when the camera sent one
        if img is not None and cv2 is not None:
            h, w = img.shape[:2]
            if w > CAM_WIDTH:
                img = cv2.resize(img, (CAM_WIDTH, int(h * CAM_WIDTH / w)))
            name = f"{len(self.take.frames) + 1:06d}.jpg"
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                (self.take.folder / "cam" / name).write_bytes(buf.tobytes())
                cam_rel = str((self.take.folder / "cam" / name).resolve())
        elif self.take.frames:
            cam_rel = self.take.frames[-1].get("cam")   # camera slower than 20 fps: repeat last image
        if cmd is not None:
            self.take.frames.append({"cmd": cmd, "act": act, "cam": cam_rel})
        # keep a steady FPS: schedule relative to the start time
        next_t = self._t0 + self._n / FPS
        delay = max(1, int((next_t - time.time()) * 1000))
        self.root.after(delay, self._tick)

    def stop(self, ask_name: bool = True) -> Take | None:
        if not self.recording:
            return None
        self.recording = False
        take = self.take
        self.take = None
        if not take or not take.frames:
            shutil.rmtree(take.folder, ignore_errors=True) if take else None
            return None
        name = take.name
        if ask_name:
            ans = simpledialog.askstring("Save take", f"Recorded {take.duration:.1f} s. Name this take:",
                                         initialvalue=name, parent=self.root)
            if ans is None:
                if messagebox.askyesno("Discard?", "Discard this recording?", parent=self.root):
                    shutil.rmtree(take.folder, ignore_errors=True)
                    return None
            else:
                name = ans
        name = unique_name(safe_name(name))
        final = TAKES_DIR / name
        os.replace(take.folder, final)
        for f in take.frames:
            if f.get("cam"):
                f["cam"] = str((final / "cam" / Path(f["cam"]).name).resolve())
        take.folder, take.name = final, name
        take.save()
        return take


def unique_name(name: str) -> str:
    cand, i = name, 2
    while (TAKES_DIR / cand).exists():
        cand = f"{name}_{i}"
        i += 1
    return cand


# ---------------------------------------------------------------------------
# simulator rendering for the editor / video (matplotlib Agg, works off-screen)
class SimRenderer:
    def __init__(self, width=640, height=600, view="Iso"):
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        import arm_simulator as sim
        self.sim = sim
        self.model = sim.GF3Model()
        self.fig = Figure(figsize=(width / 100, height / 100), dpi=100)
        self.canvas = FigureCanvasAgg(self.fig)
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        self._setup(view)
        self._cols = []

    def _setup(self, view):
        sim, ax = self.sim, self.ax
        r = 0.62
        top = sim.SHOULDER_HEIGHT + sim.UPPER_ARM_LEN + sim.FOREARM_LEN + sim.HAND_LEN + 0.08
        ax.set_xlim(-r, r)
        ax.set_ylim(-r, r)
        ax.set_zlim(0, top)
        try:
            ax.set_box_aspect((2 * r, 2 * r, top), zoom=1.3)
        except TypeError:
            ax.set_box_aspect((2 * r, 2 * r, top))
        ax.set_axis_off()
        elev, azim = sim.VIEWS.get(view, sim.VIEWS["Iso"])
        ax.view_init(elev=elev, azim=azim)

    def render(self, cmd, act=None) -> np.ndarray:
        """-> RGB image of the robot: actual pose solid (if any), commanded pose translucent."""
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        sim = self.sim
        for c in self._cols:
            c.remove()
        self._cols = []
        base = act if act else {}
        pa, ca = self.model.polygons(base, include_static=True)
        col = Poly3DCollection(pa, facecolors=ca, edgecolors="#1f2328", linewidths=0.2, alpha=sim.ACTUAL_ALPHA)
        self.ax.add_collection3d(col)
        self._cols.append(col)
        if cmd:
            pt, ct = self.model.polygons(cmd, include_static=False)
            col = Poly3DCollection(pt, facecolors=ct, edgecolors="#55606e", linewidths=0.2,
                                   alpha=sim.TARGET_ALPHA if act else 0.9)
            self.ax.add_collection3d(col)
            self._cols.append(col)
        self.canvas.draw()
        return np.asarray(self.canvas.buffer_rgba())[:, :, :3].copy()


# ---------------------------------------------------------------------------
# editor
class TakeEditor:
    def __init__(self, app):
        self.app = app                  # the GF3 control app (slider_vars, timeline_playing, root)
        self.root = app.root
        self.take: Take | None = None
        self.cursor = 0
        self.mark_in = None
        self.mark_out = None
        self.undo_stack: list[list] = []
        self.dirty = False
        self.clipboard = getattr(TakeEditor, "_clipboard", [])
        self.playing = None             # None | "preview" | "robot"
        self._renderer = None
        self._render_job = None
        self._img_refs = []

        self.win = tk.Toplevel(self.root)
        self.win.title("GF3 Takes — record, edit, play")
        self.win.geometry("1320x820")
        self.win.protocol("WM_DELETE_WINDOW", self.close)
        self._build()
        self.refresh_list()

    # ---- layout -------------------------------------------------------------
    def _build(self):
        pad = {"padx": 4, "pady": 3}
        left = ttk.Frame(self.win, padding=6)
        left.pack(side="left", fill="y")
        ttk.Label(left, text="Takes", font=("TkDefaultFont", 11, "bold")).pack(anchor="w")
        self.listbox = tk.Listbox(left, width=30, height=30, exportselection=False)
        self.listbox.pack(fill="y", expand=True)
        self.listbox.bind("<<ListboxSelect>>", lambda e: self._on_pick())
        for text, cmd in (("Rename", self.rename), ("Duplicate", self.duplicate), ("Delete take", self.delete_take),
                          ("Open folder", self.open_folder), ("Refresh", self.refresh_list)):
            ttk.Button(left, text=text, command=cmd).pack(fill="x", **pad)

        right = ttk.Frame(self.win, padding=6)
        right.pack(side="left", fill="both", expand=True)
        self.title_var = tk.StringVar(value="Select a take on the left (record one with ● Record)")
        ttk.Label(right, textvariable=self.title_var, font=("TkDefaultFont", 12, "bold")).pack(anchor="w")

        views = ttk.Frame(right)
        views.pack(fill="x", pady=4)
        self.cam_label = ttk.Label(views, text="camera", anchor="center", relief="groove")
        self.cam_label.pack(side="left", padx=4)
        self.sim_label = ttk.Label(views, text="simulator", anchor="center", relief="groove")
        self.sim_label.pack(side="left", padx=4)

        self.graph = tk.Canvas(right, height=120, bg="#ffffff", highlightthickness=1, highlightbackground="#ccc")
        self.graph.pack(fill="x", pady=(6, 0))
        self.graph.bind("<Button-1>", self._on_graph_click)
        self.graph.bind("<B1-Motion>", self._on_graph_click)
        self.graph.bind("<Configure>", lambda e: self._draw_graph())

        self.scale_var = tk.IntVar(value=0)
        self.scale = tk.Scale(right, variable=self.scale_var, from_=0, to=0, orient="horizontal",
                              showvalue=False, command=lambda v: self.set_cursor(int(float(v))))
        self.scale.pack(fill="x")
        self.pos_var = tk.StringVar(value="")
        ttk.Label(right, textvariable=self.pos_var).pack(anchor="w")

        row = ttk.Frame(right)
        row.pack(fill="x", pady=4)
        for text, cmd in (("◀◀", lambda: self.step(-FPS)), ("◀", lambda: self.step(-1)),
                          ("▶", lambda: self.step(1)), ("▶▶", lambda: self.step(FPS)),
                          ("Set In [", self.set_in), ("Set Out ]", self.set_out), ("Clear selection", self.clear_sel)):
            ttk.Button(row, text=text, command=cmd).pack(side="left", padx=2)
        self.sel_var = tk.StringVar(value="no selection")
        ttk.Label(row, textvariable=self.sel_var, foreground="#1d3557").pack(side="left", padx=10)

        row = ttk.Frame(right)
        row.pack(fill="x", pady=4)
        for text, cmd in (("Cut", self.cut), ("Copy", self.copy), ("Delete", self.delete_sel),
                          ("Paste at cursor", self.paste), ("Undo", self.undo), ("Save", self.save)):
            ttk.Button(row, text=text, command=cmd).pack(side="left", padx=2)
        self.clip_var = tk.StringVar(value="clipboard: empty")
        ttk.Label(row, textvariable=self.clip_var, foreground="#666").pack(side="left", padx=10)

        row = ttk.Frame(right)
        row.pack(fill="x", pady=4)
        ttk.Button(row, text="▶ Preview", command=self.preview).pack(side="left", padx=2)
        ttk.Button(row, text="▶ Play on robot", command=self.play_robot).pack(side="left", padx=2)
        ttk.Button(row, text="■ Stop", command=self.stop_play).pack(side="left", padx=2)
        ttk.Button(row, text="Export video", command=self.export_video).pack(side="left", padx=12)
        self.status_var = tk.StringVar(value="")
        ttk.Label(right, textvariable=self.status_var, foreground="#1d3557").pack(anchor="w", pady=4)
        ttk.Label(right, foreground="#666", text=(
            "Keys: ←/→ frame, Shift+←/→ 1 s, I / O set In / Out, Ctrl+X/C/V cut/copy/paste, Delete, Ctrl+Z undo, Ctrl+S save"
        )).pack(anchor="w")
        w = self.win
        w.bind("<Left>", lambda e: self.step(-1))
        w.bind("<Right>", lambda e: self.step(1))
        w.bind("<Shift-Left>", lambda e: self.step(-FPS))
        w.bind("<Shift-Right>", lambda e: self.step(FPS))
        w.bind("i", lambda e: self.set_in())
        w.bind("o", lambda e: self.set_out())
        w.bind("<Control-x>", lambda e: self.cut())
        w.bind("<Control-c>", lambda e: self.copy())
        w.bind("<Control-v>", lambda e: self.paste())
        w.bind("<Delete>", lambda e: self.delete_sel())
        w.bind("<Control-z>", lambda e: self.undo())
        w.bind("<Control-s>", lambda e: self.save())

    # ---- takes ----------------------------------------------------------------
    def refresh_list(self, select: str | None = None):
        self._takes = list_takes()
        self.listbox.delete(0, "end")
        for p in self._takes:
            try:
                n = len(json.loads((p / "take.json").read_text(encoding="utf-8")).get("frames", []))
            except Exception:
                n = 0
            self.listbox.insert("end", f"{p.name}   ({n / FPS:.1f} s)")
        if select:
            for i, p in enumerate(self._takes):
                if p.name == select:
                    self.listbox.selection_clear(0, "end")
                    self.listbox.selection_set(i)
                    self.listbox.see(i)
                    self._on_pick()
                    break

    def _confirm_discard(self) -> bool:
        if self.dirty and self.take:
            ans = messagebox.askyesnocancel("Unsaved changes", f"Save changes to '{self.take.name}'?", parent=self.win)
            if ans is None:
                return False
            if ans:
                self.save()
        return True

    def _on_pick(self):
        sel = self.listbox.curselection()
        if not sel:
            return
        folder = self._takes[sel[0]]
        if self.take and folder == self.take.folder:
            return
        if not self._confirm_discard():
            return
        self.stop_play()
        try:
            self.take = Take.load(folder)
        except Exception as e:
            messagebox.showerror("Take", f"Could not open {folder.name}: {e}", parent=self.win)
            return
        self.undo_stack.clear()
        self.dirty = False
        self.mark_in = self.mark_out = None
        self._update_scale()
        self.set_cursor(0)

    def open_take(self, take: Take):
        self.refresh_list(select=take.name)

    def rename(self):
        if not self.take:
            return
        ans = simpledialog.askstring("Rename", "New name:", initialvalue=self.take.name, parent=self.win)
        if not ans:
            return
        new = unique_name(safe_name(ans))
        self.save()
        target = TAKES_DIR / new
        os.replace(self.take.folder, target)
        self.take = Take.load(target)
        self.take.name = new
        self.take.save()
        self.refresh_list(select=new)

    def duplicate(self):
        if not self.take:
            return
        self.save()
        new = unique_name(self.take.name + "_copy")
        shutil.copytree(self.take.folder, TAKES_DIR / new)
        t = Take.load(TAKES_DIR / new)
        t.name = new
        t.save()
        self.refresh_list(select=new)

    def delete_take(self):
        if not self.take:
            return
        if not messagebox.askyesno("Delete take", f"Delete '{self.take.name}' permanently?", parent=self.win):
            return
        self.stop_play()
        shutil.rmtree(self.take.folder, ignore_errors=True)
        self.take = None
        self.dirty = False
        self.title_var.set("Take deleted")
        self.refresh_list()

    def open_folder(self):
        path = self.take.folder if self.take else TAKES_DIR
        path.mkdir(parents=True, exist_ok=True)
        try:
            if os.name == "nt":
                os.startfile(path)  # noqa: S606
            elif os.uname().sysname == "Darwin":
                os.system(f'open "{path}"')
            else:
                os.system(f'xdg-open "{path}" &')
        except Exception:
            pass

    # ---- cursor / view ---------------------------------------------------------
    def _update_scale(self):
        n = len(self.take.frames) if self.take else 0
        self.scale.configure(to=max(0, n - 1))
        self._draw_graph()
        if self.take:
            self.title_var.set(f"{self.take.name}{'  *' if self.dirty else ''}   "
                               f"{n} frames · {self.take.duration:.1f} s · {self.take.fps} fps")

    def step(self, d: int):
        self.set_cursor(self.cursor + d)

    def set_cursor(self, i: int):
        if not self.take or not self.take.frames:
            self.pos_var.set("")
            return
        i = max(0, min(len(self.take.frames) - 1, i))
        self.cursor = i
        if int(self.scale_var.get()) != i:
            self.scale_var.set(i)
        self.pos_var.set(f"frame {i + 1} / {len(self.take.frames)}   t = {i / self.take.fps:.2f} s")
        self._show_frame(i)
        self._draw_graph()

    def _show_frame(self, i: int, sim_now: bool = False):
        f = self.take.frames[i]
        if Image is not None:
            cam = f.get("cam")
            if cam and os.path.exists(cam):
                im = Image.open(cam)
                im.thumbnail((560, 380))
            else:
                im = Image.new("RGB", (560, 315), (40, 40, 40))
            ph = ImageTk.PhotoImage(im)
            self.cam_label.configure(image=ph, text="")
            self._img_refs = [ph, *self._img_refs[1:2]]
        # simulator render is slow: only the last requested frame is drawn
        if self._render_job:
            self.win.after_cancel(self._render_job)
        self._render_job = self.win.after(1 if sim_now else 60, lambda: self._render_sim(i))

    def _render_sim(self, i: int):
        self._render_job = None
        if not self.take or i >= len(self.take.frames) or Image is None:
            return
        try:
            if self._renderer is None:
                self._renderer = SimRenderer(480, 380)
            f = self.take.frames[i]
            rgb = self._renderer.render(f.get("cmd"), f.get("act"))
            ph = ImageTk.PhotoImage(Image.fromarray(rgb))
            self.sim_label.configure(image=ph, text="")
            self._img_refs = [self._img_refs[0] if self._img_refs else None, ph]
        except Exception as e:
            self.sim_label.configure(text=f"simulator: {e}")

    def _draw_graph(self):
        c = self.graph
        c.delete("all")
        if not self.take or not self.take.frames:
            return
        w = max(200, c.winfo_width())
        h = int(c["height"])
        n = len(self.take.frames)
        x = lambda k: 4 + (w - 8) * (k / max(1, n - 1))
        if self.mark_in is not None:
            a, b = self._sel_range()
            c.create_rectangle(x(a), 0, x(b), h, fill="#dbe9ff", outline="")
        colors = {"z": "#7f7f7f", "sh_x": "#1f77b4", "sh_y": "#2ca02c", "el_x": "#9467bd", "el_y": "#d62728", "w": "#ff7f0e"}
        step = max(1, n // 600)
        for j in JOINTS:
            pts = []
            for k in range(0, n, step):
                v = ((self.take.frames[k].get("cmd") or {}).get("L") or {}).get(j, 0.0)
                pts += [x(k), h / 2 - (v / 120.0) * (h / 2 - 6)]
            if len(pts) >= 4:
                c.create_line(*pts, fill=colors[j])
        for i, j in enumerate(JOINTS):
            c.create_text(8 + i * 58, 10, text=JOINT_LABELS[j], fill=colors[j], anchor="w", font=("TkDefaultFont", 8))
        c.create_text(w - 6, 10, text="left arm (commanded)", fill="#999", anchor="e", font=("TkDefaultFont", 8))
        cx = x(self.cursor)
        c.create_line(cx, 0, cx, h, fill="#000", width=2)

    def _on_graph_click(self, e):
        if not self.take or not self.take.frames:
            return
        w = max(200, self.graph.winfo_width())
        k = round((e.x - 4) / (w - 8) * (len(self.take.frames) - 1))
        self.set_cursor(k)

    # ---- selection / edit ---------------------------------------------------------
    def _sel_range(self):
        a = self.mark_in if self.mark_in is not None else self.cursor
        b = self.mark_out if self.mark_out is not None else self.cursor
        return (min(a, b), max(a, b))

    def _update_sel(self):
        if self.mark_in is None and self.mark_out is None:
            self.sel_var.set("no selection")
        else:
            a, b = self._sel_range()
            self.sel_var.set(f"selected frames {a + 1}–{b + 1}  ({b - a + 1} frames, {(b - a + 1) / FPS:.2f} s)")
        self._draw_graph()

    def set_in(self):
        self.mark_in = self.cursor
        if self.mark_out is None:
            self.mark_out = self.cursor
        self._update_sel()

    def set_out(self):
        self.mark_out = self.cursor
        if self.mark_in is None:
            self.mark_in = self.cursor
        self._update_sel()

    def clear_sel(self):
        self.mark_in = self.mark_out = None
        self._update_sel()

    def _push_undo(self):
        self.undo_stack.append(copy.deepcopy(self.take.frames))
        del self.undo_stack[:-30]

    def _changed(self):
        self.dirty = True
        self._update_scale()
        self.set_cursor(self.cursor)
        self._update_sel()

    def copy(self):
        if not self.take or self.mark_in is None:
            self.status_var.set("Set In and Out first (I / O)")
            return
        a, b = self._sel_range()
        TakeEditor._clipboard = self.clipboard = copy.deepcopy(self.take.frames[a:b + 1])
        self.clip_var.set(f"clipboard: {len(self.clipboard)} frames ({len(self.clipboard) / FPS:.2f} s)")

    def delete_sel(self):
        if not self.take or self.mark_in is None:
            self.status_var.set("Set In and Out first (I / O)")
            return
        a, b = self._sel_range()
        if b - a + 1 >= len(self.take.frames):
            messagebox.showwarning("Delete", "Cannot delete every frame (use 'Delete take').", parent=self.win)
            return
        self._push_undo()
        del self.take.frames[a:b + 1]
        self.cursor = min(a, len(self.take.frames) - 1)
        self.mark_in = self.mark_out = None
        self._changed()

    def cut(self):
        self.copy()
        if self.clipboard and self.mark_in is not None:
            self.delete_sel()

    def paste(self):
        if not self.take:
            return
        if not self.clipboard:
            self.status_var.set("Clipboard is empty — Copy or Cut frames first")
            return
        self._push_undo()
        at = self.cursor
        self.take.frames[at:at] = copy.deepcopy(self.clipboard)
        self.mark_in, self.mark_out = at, at + len(self.clipboard) - 1
        self._changed()

    def undo(self):
        if not self.take or not self.undo_stack:
            return
        self.take.frames = self.undo_stack.pop()
        self.cursor = min(self.cursor, len(self.take.frames) - 1)
        self._changed()

    def save(self):
        if not self.take:
            return
        self.take.save()
        self.dirty = False
        self._update_scale()
        self.status_var.set(f"saved {self.take.name}")
        self.refresh_list(select=None)

    # ---- playback -------------------------------------------------------------
    def stop_play(self):
        was_robot = self.playing == "robot"
        self.playing = None
        if was_robot:
            self.app.timeline_playing = False
            self.status_var.set("stopped")

    def preview(self):
        if not self.take or not self.take.frames:
            return
        self.stop_play()
        self.playing = "preview"
        self._play_from(self.cursor, time.time(), robot=False)

    def play_robot(self):
        if not self.take or not self.take.frames:
            return
        if self.app.serial_port is None:
            if not messagebox.askyesno("Robot not connected",
                                       "The robot is not connected. Play on the sliders and simulator only?",
                                       parent=self.win):
                return
        elif not messagebox.askokcancel(
                "Play on robot",
                f"Play '{self.take.name}' on the robot from frame {self.cursor + 1}.\n\n"
                "• The robot first moves slowly to the start pose.\n"
                "• Safety limits apply. Press ■ Stop (or close this window) to stop.\n"
                "• Is the area around the robot clear?", parent=self.win):
            return
        self.stop_play()
        self.playing = "robot"
        self.app.timeline_playing = True          # camera stops driving the sliders
        self.status_var.set("moving to the start pose …")
        self._ramp_to(self.take.frames[self.cursor].get("cmd") or {}, time.time())

    def _apply_cmd(self, cmd: dict):
        for arm, pose in (cmd or {}).items():
            for j, v in (pose or {}).items():
                key = PREFIX.get(arm, "") + SLIDER_KEY.get(j, "")
                if key in self.app.slider_vars:
                    self.app.slider_vars[key].set(float(v))
        self.app._control_dirty = True

    def _ramp_to(self, cmd: dict, last: float):
        if self.playing != "robot":
            return
        now = time.time()
        step = RAMP_DEG_PER_S * max(0.0, min(0.2, now - last))
        done = True
        for arm, pose in cmd.items():
            for j, target in pose.items():
                key = PREFIX.get(arm, "") + SLIDER_KEY.get(j, "")
                if key not in self.app.slider_vars:
                    continue
                cur = float(self.app.slider_vars[key].get())
                d = float(target) - cur
                if abs(d) > 0.5:
                    done = False
                self.app.slider_vars[key].set(cur + max(-step, min(step, d)))
        self.app._control_dirty = True
        if done:
            self.status_var.set("playing on the robot …")
            self._play_from(self.cursor, time.time(), robot=True)
        else:
            self.win.after(50, lambda: self._ramp_to(cmd, now))

    def _play_from(self, start: int, t0: float, robot: bool):
        mode = "robot" if robot else "preview"
        if self.playing != mode or not self.take:
            return
        i = start + int((time.time() - t0) * self.take.fps)
        if i >= len(self.take.frames):
            self.set_cursor(len(self.take.frames) - 1)
            self.stop_play()
            self.playing = None
            self.status_var.set("finished")
            return
        f = self.take.frames[i]
        if robot:
            self._apply_cmd(f.get("cmd"))
        self.cursor = i
        self.scale_var.set(i)
        self.pos_var.set(f"frame {i + 1} / {len(self.take.frames)}   t = {i / self.take.fps:.2f} s   ({mode})")
        self._show_frame(i)
        self._draw_graph()
        self.win.after(int(1000 / self.take.fps), lambda: self._play_from(start, t0, robot))

    # ---- export -------------------------------------------------------------
    def export_video(self):
        if not self.take or not self.take.frames:
            return
        if cv2 is None:
            messagebox.showerror("Export", "opencv (cv2) is not installed", parent=self.win)
            return
        if self.dirty:
            self.save()
        take = self.take
        out = take.folder / f"{take.name}.mp4"
        self.status_var.set(f"exporting {len(take.frames)} frames … (simulator drawing takes a while)")

        def work():
            try:
                rend = SimRenderer(640, 480)
                W, H = 1280, 480
                vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), take.fps, (W, H))
                last_cam, last_cam_img = None, None
                for k, f in enumerate(take.frames):
                    canvas = np.full((H, W, 3), 245, np.uint8)
                    img = None
                    cam = f.get("cam")
                    if cam and cam != last_cam and os.path.exists(cam):
                        img = cv2.imread(cam)
                        last_cam_img, last_cam = img, cam
                    img = last_cam_img
                    if img is not None:
                        h, w = img.shape[:2]
                        s = min(640 / w, H / h)
                        img2 = cv2.resize(img, (int(w * s), int(h * s)))
                        y0 = (H - img2.shape[0]) // 2
                        canvas[y0:y0 + img2.shape[0], :img2.shape[1]] = img2
                    sim_rgb = rend.render(f.get("cmd"), f.get("act"))
                    sim_bgr = cv2.cvtColor(sim_rgb, cv2.COLOR_RGB2BGR)
                    canvas[:, 640:640 + sim_bgr.shape[1]] = sim_bgr[:H, :640]
                    txt = f"{take.name}   {k / take.fps:6.2f} s"
                    cv2.putText(canvas, txt, (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 3)
                    cv2.putText(canvas, txt, (10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (30, 30, 30), 1)
                    vw.write(canvas)
                    if k % 20 == 0:
                        self.win.after(0, lambda k=k: self.status_var.set(
                            f"exporting … {k}/{len(take.frames)} frames"))
                vw.release()
                self.win.after(0, lambda: self.status_var.set(f"video saved: {out}"))
            except Exception as e:
                self.win.after(0, lambda e=e: self.status_var.set(f"export failed: {e}"))

        threading.Thread(target=work, daemon=True).start()

    def close(self):
        if not self._confirm_discard():
            return
        self.stop_play()
        self.win.destroy()
        if getattr(self.app, "take_editor", None) is self:
            self.app.take_editor = None
