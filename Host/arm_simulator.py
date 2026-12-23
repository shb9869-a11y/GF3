#!/usr/bin/env python3
"""
GF-3 dual arm 3D simulator window (view only - sends nothing to the robot).

Shows two poses at once:
  * TARGET : what the GUI is commanding (sliders / timeline / camera)  -> translucent
  * ACTUAL : external-encoder positions streamed by the firmware (USBSTAT) -> solid

The robot shape is a simplified model drawn from photos (pole, shoulder bar,
cycloid shoulder module with two fan-cooled motors, slate-blue arm links,
elbow differential, white wrist collar). Lengths, joint axes and colours are
all in the CONFIG section below so they can be matched to the real robot.

Optional real shapes: put STL files (exported from SolidWorks, in mm) into
Host/sim_meshes/ with the names listed in MESH_FILES. Each file replaces the
primitive of that link. Export each part in the link's local frame described
next to MESH_FILES (or fix it with MESH_OFFSETS).

Run standalone for a quick look:  python arm_simulator.py
"""
import math
import os
import struct
import tkinter as tk
from tkinter import ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# —————————————————————————————————————————————————————————————————————————————
#  CONFIG (metres / degrees) - proportions taken from the GF-3 exhibition photos
# —————————————————————————————————————————————————————————————————————————————
BASE_SIZE = 0.46            # aluminium-profile base box (square, also its height)
COLUMN_W = 0.08             # square aluminium column
SHOULDER_HEIGHT = 1.55      # floor -> shoulder differential centre
SHOULDER_Z_X = 0.12         # column centre -> shoulder Z (yaw) axis
SHOULDER_OUT = 0.07         # yaw axis -> shoulder differential housing centre
SHOULDER_PIVOT = 0.08       # housing centre -> outer face where the upper arm starts
UPPER_ARM_LEN = 0.26        # shoulder pivot -> elbow centre
FOREARM_LEN = 0.27          # elbow centre -> wrist (includes the wrist actuator)
HAND_LEN = 0.17             # wrist -> finger tips
HEAD_HEIGHT = 0.20          # mask height
NECK_LEN = 0.17             # chest top -> chin

# Robot's left arm (M1-M6) is on the viewer's right when seen from the front
# ("lower numbers are on the robot's left"). +1 = +X side of the picture.
ARM_SIDE = {"L": +1.0, "R": -1.0}

# Joint axes in the arm's local frame (x = outward from the column,
# y = backward, z = up) and the sign applied to the commanded angle.
# Flip a sign / axis here if the simulator turns the wrong way compared to the
# real robot.
#   name     : (axis, sign)
JOINT_AXES = {
    "z":    ("z", +1.0),   # M1/M7  shoulder yaw (vertical drum under the chest)
    "sh_x": ("z", +1.0),   # M2/M8  shoulder differential axis 1: twist around the upper arm
    "sh_y": ("y", -1.0),   # M3/M9  shoulder differential axis 2: raise the arm (lift)
    "el_x": ("z", +1.0),   # M4/M10 elbow differential axis 1: twist of the forearm
    "el_y": ("x", -1.0),   # M5/M11 elbow differential axis 2: bend (0..100 deg)
    "w":    ("x", +1.0),   # M6/M12 wrist side-to-side tilt (in the palm plane, 2026-12-23)
}
# Shoulder Y is the lift axis.  0 = arms stretched out horizontally to the
# sides (the real robot's zero).  From there the arm goes down or up.
# SHOULDER_LIFT_ZERO is the angle (from hanging down) that Shoulder Y = 0 means.
SHOULDER_LIFT_ZERO = 90.0
# Which way a positive Shoulder Y value moves the arm, for BOTH arms:
# 2026-12-18 (2nd check, against the real robot): +1.0 matches the robot.
# Flip this only if the simulator and the real robot disagree again.
SHOULDER_LIFT_SIGN = +1.0

# Elbow Y (bend) value at which the arm is straight.  On the real robot 0 is straight
# and larger values bend the elbow (2026-12-23, checked against the robot; the camera
# mapping follows it).  Set to 100.0 if 100 means straight.
ELBOW_STRAIGHT_AT = 0.0

# The two arms are built as mirror images, so the drawing mirrors the whole arm
# (same command -> mirror-symmetric motion). If on the real robot a joint of the
# -X arm turns the same way as its partner instead, add its name here.
MIRROR_FLIP = set()

COLORS = {
    "slate": "#5d6a80",      # arm body (blue-grey PLA)
    "slate_dark": "#4a5568",
    "plate": "#b8bec8",      # light grey printed plates
    "alu": "#c9ced6",        # aluminium profile
    "black": "#26282b",      # motors, drums, wrist actuator
    "fan": "#3a3d42",
    "red": "#c8423a",        # moteus status LEDs / encoder caps
    "white": "#ecebe7",      # mask, hands, wrist collar
    "accent": "#e07a1f",     # thumb marker so the wrist roll is easy to see
}
TARGET_ALPHA = 0.22
ACTUAL_ALPHA = 0.95

# Optional STL meshes (mm, local link frame). Frame for each link:
#   shoulder_base : origin on the yaw axis at shoulder height, z up
#   shoulder      : origin at the shoulder differential housing centre
#   upper_arm     : origin at the shoulder pivot (outer face), elbow at (0.03, 0, -UPPER_ARM_LEN)
#   forearm       : origin at elbow centre, wrist at z=-FOREARM_LEN
#   hand          : origin at the wrist, fingers toward -z, palm facing -x
MESH_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim_meshes")
MESH_FILES = {
    "shoulder_base": "shoulder_base.stl",
    "shoulder": "shoulder.stl",
    "upper_arm": "upper_arm.stl",
    "forearm": "forearm.stl",
    "hand": "hand.stl",
}
MESH_OFFSETS = {}            # name -> (dx, dy, dz) metres, applied after loading
MESH_MAX_FACES = 2500        # decimate big meshes so the view stays responsive


# —————————————————————————————————————————————————————————————————————————————
#  Small geometry helpers
# —————————————————————————————————————————————————————————————————————————————
def _rot(axis: str, deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4)
    if axis == "x":
        m[1:3, 1:3] = [[c, -s], [s, c]]
    elif axis == "y":
        m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c
    else:
        m[0:2, 0:2] = [[c, -s], [s, c]]
    return m


def _trans(x: float, y: float, z: float) -> np.ndarray:
    m = np.eye(4)
    m[0:3, 3] = (x, y, z)
    return m


def _cylinder(radius, height, axis="z", n=14, center=(0, 0, 0)):
    """Closed cylinder centred at `center`, as a list of polygons (Nx3 arrays)."""
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([radius * np.cos(t), radius * np.sin(t)], axis=1)
    h = height / 2.0
    lo = np.column_stack([ring, np.full(n, -h)])
    hi = np.column_stack([ring, np.full(n, h)])
    faces = [lo[::-1], hi]
    for i in range(n):
        j = (i + 1) % n
        faces.append(np.array([lo[i], lo[j], hi[j], hi[i]]))
    perm = {"z": [0, 1, 2], "x": [2, 0, 1], "y": [1, 2, 0]}[axis]
    c = np.asarray(center, dtype=float)
    return [f[:, perm] + c for f in faces]


def _box(sx, sy, sz, center=(0, 0, 0)):
    cx, cy, cz = center
    x, y, z = sx / 2, sy / 2, sz / 2
    v = np.array([[-x, -y, -z], [x, -y, -z], [x, y, -z], [-x, y, -z],
                  [-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z]]) + (cx, cy, cz)
    idx = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (0, 4, 7, 3)]
    return [v[list(i)] for i in idx]


def _tapered(w_top, d_top, w_bot, d_bot, z_top, z_bot):
    """Box that narrows from top to bottom (arm link look)."""
    a, b = w_top / 2, d_top / 2
    c, d = w_bot / 2, d_bot / 2
    v = np.array([[-a, -b, z_top], [a, -b, z_top], [a, b, z_top], [-a, b, z_top],
                  [-c, -d, z_bot], [c, -d, z_bot], [c, d, z_bot], [-c, d, z_bot]])
    idx = [(0, 1, 2, 3), (4, 7, 6, 5), (0, 4, 5, 1), (2, 6, 7, 3), (1, 5, 6, 2), (0, 3, 7, 4)]
    return [v[list(i)] for i in idx]


def _load_stl(path: str):
    """Minimal STL reader (binary or ASCII). Returns list of triangles in metres."""
    with open(path, "rb") as f:
        data = f.read()
    tris = []
    if data[:5].lower() == b"solid" and b"facet" in data[:512]:
        verts = []
        for line in data.decode("utf-8", errors="ignore").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                verts.append([float(v) for v in line.split()[1:4]])
        tris = np.array(verts, dtype=float).reshape(-1, 3, 3)
    else:
        n = struct.unpack("<I", data[80:84])[0]
        arr = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
        tris = arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(float)
    tris = tris / 1000.0  # mm -> m
    if len(tris) > MESH_MAX_FACES:
        step = int(math.ceil(len(tris) / MESH_MAX_FACES))
        tris = tris[::step]
    return [t for t in tris]


# —————————————————————————————————————————————————————————————————————————————
#  Robot model
# —————————————————————————————————————————————————————————————————————————————
def _ellipsoid(rx, ry, rz, center=(0, 0, 0), nu=12, nv=8):
    """Low-poly ellipsoid (for the mask head)."""
    polys = []
    us = np.linspace(0, 2 * math.pi, nu + 1)
    vs = np.linspace(-math.pi / 2, math.pi / 2, nv + 1)
    c = np.asarray(center, dtype=float)

    def pt(u, v):
        return np.array([rx * math.cos(v) * math.cos(u), ry * math.cos(v) * math.sin(u), rz * math.sin(v)]) + c

    for i in range(nu):
        for j in range(nv):
            polys.append(np.array([pt(us[i], vs[j]), pt(us[i + 1], vs[j]), pt(us[i + 1], vs[j + 1]), pt(us[i], vs[j + 1])]))
    return polys


def _paint(polys, color):
    return [(p, color) for p in polys]


class GF3Model:
    """Builds the coloured polygon soup for a given pose."""

    def __init__(self):
        self.meshes = {}
        for name, fname in MESH_FILES.items():
            path = os.path.join(MESH_DIR, fname)
            if os.path.exists(path):
                try:
                    tris = _load_stl(path)
                    off = np.array(MESH_OFFSETS.get(name, (0, 0, 0)), dtype=float)
                    self.meshes[name] = [t + off for t in tris]
                except Exception as exc:  # keep primitives if a mesh is broken
                    print(f"[SIM] mesh {fname} ignored: {exc}")
        self._static = self._build_static()
        self._links = self._build_links()

    @property
    def mesh_names(self):
        return sorted(self.meshes)

    # Static part: base box, square column, chest frame, neck and mask head
    def _build_static(self):
        P = []
        b, h = BASE_SIZE, BASE_SIZE * 0.9
        # base box made of profile edges + top plate
        for sx in (-1, 1):
            for sy in (-1, 1):
                P += _paint(_box(0.03, 0.03, h, center=(sx * (b / 2 - 0.015), sy * (b / 2 - 0.015), h / 2)), COLORS["alu"])
        for z in (0.03, h - 0.015):
            P += _paint(_box(b, 0.03, 0.03, center=(0, -(b / 2 - 0.015), z)), COLORS["alu"])
            P += _paint(_box(b, 0.03, 0.03, center=(0, (b / 2 - 0.015), z)), COLORS["alu"])
            P += _paint(_box(0.03, b, 0.03, center=(-(b / 2 - 0.015), 0, z)), COLORS["alu"])
            P += _paint(_box(0.03, b, 0.03, center=((b / 2 - 0.015), 0, z)), COLORS["alu"])
        P += _paint(_box(b, b, 0.012, center=(0, 0, h)), COLORS["plate"])
        # square column
        col_top = SHOULDER_HEIGHT - 0.10
        P += _paint(_box(COLUMN_W, COLUMN_W, col_top - h, center=(0, 0, (col_top + h) / 2)), COLORS["alu"])
        # electronics boxes on the column (moteus/teensy area)
        P += _paint(_box(0.10, 0.05, 0.16, center=(0, -0.06, SHOULDER_HEIGHT - 0.38)), COLORS["slate_dark"])
        # chest frame: plate carrying both yaw drums
        cz = SHOULDER_HEIGHT - 0.10
        P += _paint(_box(2 * SHOULDER_Z_X + 0.10, 0.12, 0.03, center=(0, 0, cz)), COLORS["plate"])
        P += _paint(_box(0.10, 0.10, 0.06, center=(0, 0, cz - 0.05)), COLORS["slate_dark"])
        # neck (two small actuators) + mask head
        nz = cz + 0.015
        P += _paint(_box(0.04, 0.04, NECK_LEN, center=(0, 0, nz + NECK_LEN / 2)), COLORS["black"])
        P += _paint(_cylinder(0.035, 0.05, axis="x", center=(0, 0, nz + NECK_LEN * 0.55)), COLORS["black"])
        P += _paint(_cylinder(0.035, 0.05, axis="y", center=(0, 0, nz + NECK_LEN * 0.85)), COLORS["black"])
        hz = nz + NECK_LEN + HEAD_HEIGHT * 0.45
        P += _paint(_ellipsoid(0.075, 0.09, HEAD_HEIGHT / 2, center=(0, 0.01, hz)), COLORS["white"])
        return P

    # Link-local geometry (before transforms)
    def _build_links(self):
        L = {}
        # Yaw drum under the chest plate + bracket up to the shoulder housing
        base = []
        base += _paint(_cylinder(0.05, 0.08, center=(0, 0, -0.17)), COLORS["black"])
        base += _paint(_box(0.05, 0.012, 0.05, center=(0, -0.055, -0.17)), COLORS["fan"])
        base += _paint(_cylinder(0.06, 0.015, center=(0, 0, -0.12)), COLORS["plate"])
        base += _paint(_box(0.08, 0.09, 0.08, center=(SHOULDER_OUT * 0.5, 0, -0.06)), COLORS["slate"])
        L["shoulder_base"] = base

        # Shoulder differential: horizontal housing (axis along x) with two
        # fan-cooled motors on top, front and back, like the photos
        sh = []
        sh += _paint(_cylinder(0.075, 0.11, axis="x", center=(0, 0, 0), n=18), COLORS["plate"])
        sh += _paint(_cylinder(0.08, 0.02, axis="x", center=(SHOULDER_PIVOT - 0.01, 0, 0), n=18), COLORS["slate_dark"])
        for dy in (-0.05, 0.05):
            sh += _paint(_cylinder(0.042, 0.05, axis="z", center=(-0.01, dy, 0.07)), COLORS["black"])
            sh += _paint(_box(0.06, 0.06, 0.01, center=(-0.01, dy, 0.10)), COLORS["fan"])
            sh += _paint(_box(0.012, 0.012, 0.012, center=(0.02, dy, 0.10)), COLORS["red"])
        L["shoulder"] = sh

        # Upper arm: short stub out of the shoulder, slate body down to the elbow,
        # small fan-cooled actuator on the front
        ua = []
        ua += _paint(_cylinder(0.055, 0.04, axis="x", center=(0.02, 0, 0)), COLORS["slate_dark"])
        ua += _paint(_tapered(0.075, 0.075, 0.06, 0.06, -0.02, -UPPER_ARM_LEN + 0.06), COLORS["slate"])
        ua += _paint(_cylinder(0.038, 0.045, axis="y", center=(0.0, -0.055, -0.12)), COLORS["black"])
        ua += _paint(_box(0.05, 0.01, 0.05, center=(0.0, -0.08, -0.12)), COLORS["fan"])
        ua += _paint(_box(0.012, 0.012, 0.012, center=(0.03, -0.045, -0.07)), COLORS["red"])
        for p in ua:  # move arm geometry slightly outward from the pivot
            p[0][:, 0] += 0.03
        L["upper_arm"] = ua

        # Elbow differential housing (two round modules side by side)
        el = []
        el += _paint(_cylinder(0.05, 0.10, axis="x", center=(0, 0, 0)), COLORS["black"])
        el += _paint(_cylinder(0.055, 0.015, axis="x", center=(0.055, 0, 0)), COLORS["plate"])
        el += _paint(_cylinder(0.055, 0.015, axis="x", center=(-0.055, 0, 0)), COLORS["plate"])
        L["elbow"] = el

        # Forearm: slate link, black wrist actuator block, white collar at the wrist
        fa = []
        fa += _paint(_tapered(0.065, 0.06, 0.055, 0.055, -0.04, -FOREARM_LEN * 0.55), COLORS["slate"])
        fa += _paint(_box(0.06, 0.07, FOREARM_LEN * 0.35, center=(0, 0, -FOREARM_LEN * 0.72)), COLORS["black"])
        fa += _paint(_box(0.012, 0.012, 0.012, center=(0.032, -0.02, -FOREARM_LEN * 0.65)), COLORS["red"])
        fa += _paint(_cylinder(0.04, 0.03, center=(0, 0, -FOREARM_LEN + 0.015)), COLORS["white"])
        L["forearm"] = fa

        # Hand: palm facing the body (-x) at w=0, fingers down, thumb forward
        hd = []
        palm_h = HAND_LEN * 0.45
        hd += _paint(_box(0.022, 0.075, palm_h, center=(0, 0, -palm_h / 2)), COLORS["white"])
        finger_len = HAND_LEN - palm_h
        for i, fy in enumerate((-0.026, -0.009, 0.009, 0.026)):
            ln = finger_len * (0.85 if i in (0, 3) else 1.0)
            hd += _paint(_box(0.016, 0.014, ln, center=(-0.004, fy, -palm_h - ln / 2)), COLORS["white"])
        # thumb (orange) toward the front so the wrist roll is obvious
        hd += _paint(_box(0.016, 0.04, 0.016, center=(-0.012, -0.055, -palm_h * 0.45)), COLORS["accent"])
        L["hand"] = hd

        # Real meshes override primitives when present
        for name, tris in self.meshes.items():
            if name in L:
                L[name] = [(t, COLORS["slate"]) for t in tris]
        return L

    def joint_frames(self, side: str, q: dict):
        """Return 4x4 world transforms for each link of one arm."""
        s = ARM_SIDE[side]

        def R(name, value):
            axis, sign = JOINT_AXES[name]
            if s < 0 and name in MIRROR_FLIP:
                sign = -sign
            return _rot(axis, sign * value)

        # Local frame: x points away from the column on both sides (mirrored)
        mirror = np.diag([s, 1.0, 1.0, 1.0])
        root = _trans(s * SHOULDER_Z_X, 0, SHOULDER_HEIGHT) @ mirror
        f = {}
        f["shoulder_base"] = root @ R("z", q["z"])
        f["shoulder"] = f["shoulder_base"] @ _trans(SHOULDER_OUT, 0, 0)
        pivot = f["shoulder"] @ _trans(SHOULDER_PIVOT, 0, 0)
        arm = pivot @ R("sh_y", SHOULDER_LIFT_SIGN * q["sh_y"] + SHOULDER_LIFT_ZERO) @ R("sh_x", q["sh_x"])
        f["upper_arm"] = arm
        elbow = arm @ _trans(0.03, 0, -UPPER_ARM_LEN)
        f["elbow"] = elbow
        bend = (ELBOW_STRAIGHT_AT - q["el_y"]) if ELBOW_STRAIGHT_AT else q["el_y"]
        fore = elbow @ R("el_x", q["el_x"]) @ R("el_y", bend)
        f["forearm"] = fore
        f["hand"] = fore @ _trans(0, 0, -FOREARM_LEN) @ R("w", q["w"])
        return f, s

    def polygons(self, poses: dict, include_static=True):
        """poses: {"L": q, "R": q} -> (list of Nx3 arrays, list of colours)"""
        polys, cols = [], []
        if include_static:
            for p, c in self._static:
                polys.append(p)
                cols.append(c)
        for side, q in poses.items():
            if q is None:
                continue
            frames, s = self.joint_frames(side, q)
            for name, parts in self._links.items():
                m = frames[name]
                rot, tr = m[:3, :3], m[:3, 3]
                for p, c in parts:
                    polys.append(p @ rot.T + tr)
                    cols.append(c)
        return polys, cols


# —————————————————————————————————————————————————————————————————————————————
#  Window
# —————————————————————————————————————————————————————————————————————————————
ZERO_POSE = {"z": 0.0, "sh_x": 0.0, "sh_y": 0.0, "el_x": 0.0, "el_y": 0.0, "w": 0.0}

VIEWS = {
    "Front": (8, -90),
    "Side": (8, 0),
    "Top": (88, -90),
    "Iso": (22, -60),
}


class ArmSimulatorWindow:
    """
    get_target(): -> {"L": pose_dict, "R": pose_dict} in degrees
    get_actual(): -> same, or None when no telemetry is coming in
    """

    def __init__(self, master, get_target, get_actual=None, period_ms=120):
        self.get_target = get_target
        self.get_actual = get_actual or (lambda: None)
        self.period_ms = period_ms
        self.model = GF3Model()

        self.win = tk.Toplevel(master)
        self.win.title("GF-3 Simulator (view only)")
        self.win.geometry("900x820")
        self.win.protocol("WM_DELETE_WINDOW", self.close)

        bar = ttk.Frame(self.win, padding=6)
        bar.pack(fill=tk.X)
        self.show_target = tk.BooleanVar(value=True)
        self.show_actual = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="Target (commanded)", variable=self.show_target).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(bar, text="Actual (encoders)", variable=self.show_actual).pack(side=tk.LEFT, padx=4)
        for name in VIEWS:
            ttk.Button(bar, text=name, width=6, command=lambda n=name: self.set_view(n)).pack(side=tk.LEFT, padx=2)
        self.info_var = tk.StringVar(value="")
        ttk.Label(bar, textvariable=self.info_var, foreground="#1d3557").pack(side=tk.LEFT, padx=10)

        self.fig = Figure(figsize=(8.6, 7.6), dpi=100)
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.win)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self._setup_axes()
        self.set_view("Iso")
        self._col_target = None
        self._col_actual = None
        self._closed = False
        self._tick()

    def _setup_axes(self):
        ax = self.ax
        r = 0.62
        top = SHOULDER_HEIGHT + UPPER_ARM_LEN + FOREARM_LEN + HAND_LEN + 0.08  # room for a raised arm
        ax.set_xlim(-r, r)
        ax.set_ylim(-r, r)
        ax.set_zlim(0, top)
        try:
            ax.set_box_aspect((2 * r, 2 * r, top), zoom=1.3)
        except TypeError:  # older matplotlib without zoom
            ax.set_box_aspect((2 * r, 2 * r, top))
        ax.set_axis_off()
        # floor grid
        g = np.linspace(-r, r, 9)
        for v in g:
            ax.plot([v, v], [-r, r], [0, 0], color="#d9dde3", linewidth=0.6)
            ax.plot([-r, r], [v, v], [0, 0], color="#d9dde3", linewidth=0.6)
        for side, sx in ARM_SIDE.items():
            ax.text(sx * 0.48, 0, SHOULDER_HEIGHT + 0.12, f"{side} arm",
                    color="#1d3557", fontsize=12, ha="center", fontweight="bold")
        ax.text(0, -r, 0, "front", color="#8a8f98", fontsize=9, ha="center")

    def set_view(self, name):
        elev, azim = VIEWS[name]
        self.ax.view_init(elev=elev, azim=azim)
        self.canvas.draw_idle()

    def _replace(self, old, polys, cols, alpha, edge):
        if old is not None:
            old.remove()
        if not polys:
            return None
        col = Poly3DCollection(polys, facecolors=cols, edgecolors=edge, linewidths=0.2, alpha=alpha)
        self.ax.add_collection3d(col)
        return col

    def _tick(self):
        if self._closed:
            return
        try:
            target = self.get_target() if self.show_target.get() else None
            actual = self.get_actual() if self.show_actual.get() else None

            # Static parts drawn once with the solid layer (or target if no actual)
            if actual:
                pa, ca = self.model.polygons(actual, include_static=True)
                self._col_actual = self._replace(self._col_actual, pa, ca, ACTUAL_ALPHA, "#1f2328")
            else:
                self._col_actual = self._replace(self._col_actual, *self.model.polygons({}, True), ACTUAL_ALPHA, "#1f2328")

            if target:
                pt, ct = self.model.polygons(target, include_static=False)
                alpha = TARGET_ALPHA if actual else 0.9
                self._col_target = self._replace(self._col_target, pt, ct, alpha, "#55606e")
            else:
                self._col_target = self._replace(self._col_target, [], [], 0, None)

            mesh_txt = f" | meshes: {', '.join(self.model.mesh_names)}" if self.model.mesh_names else ""
            if actual is None and self.show_actual.get():
                self.info_var.set("Actual: no telemetry (target only)" + mesh_txt)
            else:
                self.info_var.set(mesh_txt.strip(" |"))
            self.canvas.draw_idle()
        except Exception as exc:
            self.info_var.set(f"sim error: {exc}")
        self.win.after(self.period_ms, self._tick)

    def close(self):
        self._closed = True
        try:
            self.win.destroy()
        except Exception:
            pass

    def exists(self):
        try:
            return (not self._closed) and bool(self.win.winfo_exists())
        except Exception:
            return False

    def lift(self):
        self.win.deiconify()
        self.win.lift()


# —————————————————————————————————————————————————————————————————————————————
#  Standalone demo: sliders drive a pose (no robot needed)
# —————————————————————————————————————————————————————————————————————————————
def _demo():
    root = tk.Tk()
    root.title("GF-3 Simulator demo controls")
    vars_ = {}
    ranges = {"z": (-90, 90), "sh_x": (-60, 60), "sh_y": (-90, 90),
              "el_x": (-60, 60), "el_y": (0, 100), "w": (-90, 90)}
    for c, side in enumerate(("L", "R")):
        box = ttk.LabelFrame(root, text=f"{side} arm", padding=4)
        box.grid(row=0, column=c, padx=4, pady=4)
        for r, (k, (lo, hi)) in enumerate(ranges.items()):
            v = tk.DoubleVar(value=20.0 if k == "el_y" else 0.0)
            vars_[(side, k)] = v
            ttk.Label(box, text=k).grid(row=r, column=0, sticky="w")
            tk.Scale(box, variable=v, from_=lo, to=hi, orient=tk.HORIZONTAL, length=180).grid(row=r, column=1)

    def target():
        return {s: {k: vars_[(s, k)].get() for k in ranges} for s in ("L", "R")}

    ArmSimulatorWindow(root, target)
    root.mainloop()


if __name__ == "__main__":
    _demo()
