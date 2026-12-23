#!/usr/bin/env python3
import threading
import time
import json
import subprocess
import numpy as np
import base64
import math
import sys
import importlib
import os
import urllib.request
from datetime import datetime
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox

import serial
import serial.tools.list_ports

try:
    from arm_simulator import ArmSimulatorWindow
    _sim_import_error = None
except Exception as exc:  # simulator is optional
    ArmSimulatorWindow = None
    _sim_import_error = exc

try:
    import motion_recorder
    _rec_import_error = None
except Exception as exc:  # recorder is optional
    motion_recorder = None
    _rec_import_error = exc

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

_cv2_import_error = None
_mp_import_error = None

try:
    import cv2
except Exception as exc:
    cv2 = None
    _cv2_import_error = exc

try:
    import mediapipe as mp
except Exception as exc:
    mp = None
    _mp_import_error = exc


MOTOR_COLORS = {
    1: "#d62828",
    2: "#f77f00",
    3: "#fcbf49",
    4: "#2a9d8f",
    5: "#277da1",
    6: "#6a4c93",
}
# Right arm (M7-M12) reuses the same palette per joint.
for _m in range(7, 13):
    MOTOR_COLORS[_m] = MOTOR_COLORS[_m - 6]

# ——— Dual arm layout ———
# Left arm : CAN Bus 1, Moteus ID 1-6 -> firmware M1-M6
# Right arm: CAN Bus 2, Moteus ID 7-12 -> firmware M7-M12
# GUI keys: left arm keeps the original names ("m1_pos_deg", "sh_x" ...),
#           right arm uses the same names with an "r_" prefix.
ARM_DEFS = [
    # (tag, title, key prefix, motor number offset)
    ("L", "LEFT ARM  - Bus 1, ID 1-6 (M1-M6)", "", 0),
    ("R", "RIGHT ARM - Bus 2, ID 7-12 (M7-M12)", "r_", 6),
]
ARM_PREFIXES = [a[2] for a in ARM_DEFS]
NUM_MOTORS = 12
# Engage keys in firmware bit order within one arm (bit0..5)
ARM_AXIS_KEYS = ["m1", "sh_x", "sh_y", "el_x", "el_y", "m6"]
# Slider keys for one arm, with defaults
ARM_SLIDER_DEFAULTS = {
    "m1_pos_deg": 0.0,
    "m1_vel": 1.5,
    "sh_x_deg": 0.0,
    "sh_y_deg": 0.0,
    "sh_vel": 2.0,
    "el_x_deg": 0.0,
    "el_y_deg": 20.0,
    "el_vel": 3.0,
    "m6_pos_deg": 0.0,
    "m6_vel": 1.5,
}
# Robot zero pose = person's T-pose (arms stretched out to the sides).
# el_y 0 = straight elbow, larger = more bent (real robot convention, checked 2026-12-23;
# the camera mapping and the simulator follow it).
ARM_TPOSE = {
    "m1_pos_deg": 0.0,
    "sh_x_deg": 0.0,
    "sh_y_deg": 0.0,
    "el_x_deg": 0.0,
    "el_y_deg": 0.0,
    "m6_pos_deg": 0.0,
}
# Hard safety limits (deg) applied to EVERY command sent to the Teensy, whatever the sliders,
# the camera mapping or a timeline say. Keep them inside the mechanical range of GF3.
SAFE_LIMITS = {
    "m1_pos_deg": (-90.0, 90.0),
    "sh_x_deg": (-60.0, 60.0),
    "sh_y_deg": (-90.0, 90.0),
    "el_x_deg": (-60.0, 60.0),
    "el_y_deg": (0.0, 100.0),
    "m6_pos_deg": (-45.0, 45.0),     # wrist side-to-side tilt
}
# Fastest the camera may move each joint (deg/s). M1/M7 has its own "Sh Z Max deg/s".
CAMERA_MAX_RATE = {"sh_x": 90.0, "sh_y": 90.0, "el_x": 90.0, "el_y": 120.0, "m6": 60.0}
TPOSE_COUNTDOWN_S = 3.0
TPOSE_HOLD_S = 0.5        # after the countdown, the T-pose must be held this long
TPOSE_TIMEOUT_S = 10.0    # give up if no T-pose is seen within this time after the countdown
# mapped key -> (T-pose value, min, max) used for the T-pose zero offsets
TPOSE_ZERO_KEYS = {
    "sh_x": (0.0, -90.0, 90.0),
    "el_x": (0.0, -90.0, 90.0),
    "el_y": (0.0, 0.0, 100.0),
    "m6": (0.0, -45.0, 45.0),
}

ARM_CENTER_POSE = {
    "m1_pos_deg": 0.0,
    "sh_x_deg": 0.0,
    "sh_y_deg": 0.0,
    "el_x_deg": 0.0,
    "el_y_deg": 20.0,
    "m6_pos_deg": 0.0,
}

TEMP_WARN_C = 60.0
TEMP_CRIT_C = 70.0
TORQUE_WARN_ABS = 4.0
TORQUE_CRIT_ABS = 8.0

POSITION_Y_MIN = -0.35
POSITION_Y_MAX = 0.35
TEMP_Y_MIN = 0.0
TEMP_Y_MAX = 95.0
# Use a tighter fixed torque range so small changes are visible.
TORQUE_Y_MIN = -2.0
TORQUE_Y_MAX = 2.0

FAULT_CODE_MAP = {
    0: "ok",
    1: "dma stream transfer error",
    2: "dma stream fifo error",
    3: "uart overrun",
    4: "uart framing",
    5: "uart noise",
    6: "uart buffer overrun",
    7: "uart parity",
    32: "calibration fault",
    33: "motor driver fault",
    34: "over voltage",
    35: "encoder fault",
    36: "motor not configured",
    37: "pwm cycle overrun",
    38: "over temperature",
    39: "outside configured position limit",
    40: "under voltage",
    41: "config changed while active",
    42: "theta invalid (commutation encoder)",
    43: "position invalid (output encoder)",
    44: "driver enable fault",
    45: "stop position deprecated",
    46: "timing violation",
    47: "bemf feedforward without accel limit",
    48: "invalid limits",
    49: "position control error",
    50: "velocity control error",
    96: "limit: servo.max_velocity",
    97: "limit: servo.max_power_W",
    98: "limit: max system voltage",
    99: "limit: servo.max_current_A",
    100: "limit: servo.fault_temperature",
    101: "limit: servo.motor_fault_temperature",
    102: "limit: commanded max torque",
    103: "limit: servopos bounds",
    104: "limit: flux braking",
    105: "limit: field weakening",
}


def fault_is_limit(code: int) -> bool:
    return 96 <= code <= 105


class GF3UsbControlGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("GF3 USB Wired Control - Dual Arm")
        self.root.geometry("1840x980")

        self.serial_port = None
        self.reader_thread = None
        self.reader_running = False

        self.control_enabled = tk.BooleanVar(value=True)
        self.port_var = tk.StringVar(value="")
        self.baud_var = tk.IntVar(value=115200)
        self.status_var = tk.StringVar(value="Disconnected")
        self._updating_engage_ui = False

        # Per-axis engage, both arms: "m1".."m6" (left), "r_m1".."r_m6" (right)
        self.axis_engage_vars = {
            prefix + key: tk.BooleanVar(value=True)
            for prefix in ARM_PREFIXES
            for key in ARM_AXIS_KEYS
        }
        self.arm_engage_vars = {prefix: tk.BooleanVar(value=True) for prefix in ARM_PREFIXES}
        self.master_engage_var = tk.BooleanVar(value=True)

        self.history_len = 240
        self.time_history = deque(maxlen=self.history_len)
        self.data_history = {
            motor_id: {
                "pos": deque(maxlen=self.history_len),
                "temp": deque(maxlen=self.history_len),
                "fet_temp": deque(maxlen=self.history_len),
                "vel": deque(maxlen=self.history_len),
                "torque": deque(maxlen=self.history_len),
            }
            for motor_id in range(1, NUM_MOTORS + 1)
        }
        self.latest = {}
        self.detail_plots = {}
        self.row_graph_hosts = {}
        self.graph_canvases = []
        self._plot_canvas_cursor = 0
        self.last_stat_rx = 0.0
        self.last_tx_error = ""
        self.last_tx_error_time = 0.0
        self.debug_console_enabled = True
        self.tx_ctrl_count = 0
        self.tx_other_count = 0
        self.rx_stat_count = 0
        self.rx_other_count = 0
        self.last_rx_other_line = ""
        self._tx_ctrl_log_counter = 0
        self._rx_stat_log_counter = 0

        self.log_dir = os.path.join(os.path.dirname(__file__), "logs")
        os.makedirs(self.log_dir, exist_ok=True)
        self.session_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_path = os.path.join(self.log_dir, f"gui_session_{self.session_id}.log")
        self.log_fp = open(self.log_path, "a", encoding="utf-8", buffering=1)
        self._log_event("SESSION", f"start pid={os.getpid()} cwd={os.getcwd()}")
        self._log_event("SESSION", f"python={sys.executable}")

        self.timeline_keyframes = []
        self.timeline_playing = False
        self.timeline_paused = False
        self.timeline_start_wall = 0.0
        self.timeline_elapsed_at_pause = 0.0
        self.timeline_loop_var = tk.BooleanVar(value=False)
        self.timeline_time_var = tk.DoubleVar(value=0.0)
        self.timeline_status_var = tk.StringVar(value="Timeline: idle")
        self.timeline_scrub_var = tk.DoubleVar(value=0.0)
        self.timeline_window = None
        self.timeline_listbox = None
        self.timeline_scrub_scale = None
        self._timeline_scrub_internal_update = False
        self.timeline_drag_from_idx = None
        self.timeline_drag_target_idx = None

        self.camera_window = None
        self.camera_status_var = tk.StringVar(value="Camera: idle")
        self.camera_debug_var = tk.StringVar(value="Camera debug: not started")
        self.camera_apply_var = tk.BooleanVar(value=True)
        self.camera_mirror_var = tk.BooleanVar(value=True)
        self.camera_overlay_var = tk.BooleanVar(value=True)
        self.camera_smoothing_var = tk.DoubleVar(value=0.35)
        # Which robot arm the camera drives: "L", "R" or "LR"
        self.camera_target_var = tk.StringVar(value="LR")
        self.wrist_source_var = tk.StringVar(value="Bend as seen")
        # Which joint groups follow the camera. Unticked groups keep their slider value.
        self.camera_follow = {
            "shoulder": tk.BooleanVar(value=True),   # M1/M7, Shoulder X, Shoulder Y
            "elbow": tk.BooleanVar(value=True),      # Elbow X, Elbow Y
            "wrist": tk.BooleanVar(value=True),      # M6/M12
        }
        # Pose source: this app's own webcam + MediaPipe, or the BodyTracker3D server
        # (YOLO + MediaPipe full, metric 3D "world" landmarks over WebSocket)
        self.camera_source_var = tk.StringVar(value="BodyTracker3D")
        self.bt3d_url_var = tk.StringVar(value="ws://127.0.0.1:8765")
        # BodyTracker3D folder: the control program starts its server by itself
        # order: BODYTRACKER3D_DIR env > GF3/lab/BodyTracker3D (GF3 Lab bundle) > ~/Desktop/BodyTracker3D
        _bundled = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "lab", "BodyTracker3D")
        self.bt3d_dir = os.environ.get("BODYTRACKER3D_DIR") or (
            _bundled if os.path.exists(os.path.join(_bundled, "server.py"))
            else os.path.join(os.path.expanduser("~"), "Desktop", "BodyTracker3D"))
        self.bt3d_proc = None
        self.camera_world_mode = False
        self.camera_running = False
        self.camera_thread = None
        self.camera_apply_enabled = True
        self.camera_mirror_enabled = True
        self.camera_overlay_enabled = True
        self.camera_smoothing = 0.35
        # Smoothing state per body side ("R" / "L" landmark set), so both arms can be tracked
        self.camera_filtered_angles = {}
        self.camera_wrist_history = {"R": deque(maxlen=5), "L": deque(maxlen=5)}
        self.camera_wrist_dev_history = {"R": deque(maxlen=5), "L": deque(maxlen=5)}
        self.camera_rate_state = {}   # (arm, key) -> (value, time) for CAMERA_MAX_RATE
        self.camera_m1_state = {}   # per robot arm: last M1/M7 value sent by the camera
        # Forward/back swing from how short the upper arm looks on screen (no depth guess):
        # ref = on-screen upper-arm length / shoulder width when the arm is in the image plane
        self.camera_swing_ref = {}      # side -> {"cal": T-pose value or None, "max": running max}
        self.camera_swing_last_r = {}   # side -> latest ratio (for the calibrate button)
        self.camera_swing_last_f = {}   # side -> on-screen / real upper-arm length (1 = in image plane)
        self.camera_arm2d = {}          # side -> (deg away from "straight out", on-screen ratio)
        self.camera_aspect = 4.0 / 3.0  # frame width / height (landmarks are normalised per axis)
        # T-pose calibration: countdown end time, and per robot arm offsets added after mapping
        self.camera_tpose_deadline = None
        self.camera_tpose_ok_since = None
        self.camera_zero_offsets = {}   # arm -> {mapped key: offset}
        self.camera_map_vars = {
            "m1_min": tk.DoubleVar(value=-90.0),
            "m1_max": tk.DoubleVar(value=90.0),
            "sh_x_min": tk.DoubleVar(value=-60.0),
            "sh_x_max": tk.DoubleVar(value=60.0),
            "sh_y_min": tk.DoubleVar(value=-90.0),
            "sh_y_max": tk.DoubleVar(value=90.0),
            "el_x_min": tk.DoubleVar(value=-60.0),
            "el_x_max": tk.DoubleVar(value=60.0),
            "el_y_min": tk.DoubleVar(value=0.0),
            "el_y_max": tk.DoubleVar(value=100.0),
            "m6_min": tk.DoubleVar(value=-30.0),   # wrist tilt range from the camera (conservative)
            "m6_max": tk.DoubleVar(value=30.0),
            # Shoulder Z (M1/M7) = forward/back swing of the upper arm seen from above.
            # 0 = arm out to the side.  Gain -1: arm forward -> negative M1/M7, which the
            # simulator draws as forward (simulator: + = backward).  Use +1 if the robot is opposite.
            "sh_z_offset": tk.DoubleVar(value=0.0),
            "sh_z_gain": tk.DoubleVar(value=-1.0),
            "sh_z_rate": tk.DoubleVar(value=60.0),     # max deg/s the camera may move M1/M7
            "sh_z_allow_back": tk.DoubleVar(value=0.0),  # 1 = allow backward swing (uses depth guess)
            # Shoulder Y: 0 = arms stretched out to the sides (T-pose), + = down, - = up.
            # Body angle torso<->upper arm: 180 (arm up) -> Sh Y min (-90), 0 (arm down) -> Sh Y max (+90),
            # so 90 (arm horizontal) -> 0.  Matches the simulator and the robot (+ lowers the arm).
            # In Zero: body angle that means Sh Y = 0 (arms out).  In Max: body angle read
            # when the arms hang down (the camera reads about 20, not 0, from video 2026-12-18).
            "sh_y_in_min": tk.DoubleVar(value=20.0),
            "sh_y_in_zero": tk.DoubleVar(value=90.0),
            "sh_y_in_max": tk.DoubleVar(value=180.0),
            "wrist_gain": tk.DoubleVar(value=8.0),
            "el_x_scale": tk.DoubleVar(value=70.0),
            "sh_x_deadband": tk.DoubleVar(value=4.0),
            "sh_x_tanh_scale": tk.DoubleVar(value=35.0),
        }

        self._build_ui()
        self._refresh_ports()
        self.root.after(2000, self._auto_refresh_ports)

        self.last_send = 0.0
        self.last_enable_refresh = 0.0
        self._control_dirty = True
        self.root.after(30, self._control_tick)
        self.root.after(200, self._status_tick)
        self.root.after(1000, self._debug_tick)
        self.root.after(500, self._plot_tick)
        self.root.after(700, self._fault_tick)

    def _log_event(self, tag: str, message: str) -> None:
        ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        line = f"{ts} [{tag}] {message}"
        print(line, flush=True)
        if self.log_fp:
            self.log_fp.write(line + "\n")

    def _close_log(self) -> None:
        if self.log_fp:
            try:
                self._log_event("SESSION", "stop")
            except Exception:
                pass
            try:
                self.log_fp.flush()
                self.log_fp.close()
            except Exception:
                pass
            self.log_fp = None

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill=tk.X)

        ttk.Label(top, text="Port").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=34, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=4)

        ttk.Label(top, text="Baud").pack(side=tk.LEFT, padx=(12, 0))
        ttk.Entry(top, textvariable=self.baud_var, width=8).pack(side=tk.LEFT, padx=4)

        self.connect_btn = ttk.Button(top, text="Connect", command=self._toggle_connection)
        self.connect_btn.pack(side=tk.LEFT, padx=8)

        ttk.Checkbutton(top, text="Enable Control Stream", variable=self.control_enabled).pack(side=tk.LEFT, padx=8)
        ttk.Label(top, textvariable=self.status_var, foreground="#1d3557").pack(side=tk.LEFT, padx=14)

        content = ttk.Frame(self.root, padding=8)
        content.pack(fill=tk.BOTH, expand=True)

        table = ttk.LabelFrame(content, text="Motor Rows: Control + Graph", padding=8)
        table.pack(fill=tk.X, pady=(0, 6))

        self._build_controls(table)
        self._build_graphs(table)

        status_box = ttk.Frame(content)
        status_box.pack(fill=tk.BOTH, expand=True)

        self.fault_text = tk.Text(status_box, height=16, width=58)
        self.fault_text.pack(fill=tk.BOTH, expand=True, pady=4)
        self.fault_text.tag_configure("title", foreground="#1d3557")
        self.fault_text.tag_configure("ok", foreground="#2a9d8f")
        self.fault_text.tag_configure("warn", foreground="#f4a261")
        self.fault_text.tag_configure("crit", foreground="#d62828")
        self.fault_text.tag_configure("fault", foreground="#7b2cbf")
        self.fault_text.tag_configure("muted", foreground="#6c757d")

        legend = ttk.Label(
            status_box,
            text=(
                "Thresholds: TEMP warn>=60C, crit>=70C | "
                "|TORQUE| warn>=4.0, crit>=8.0"
            ),
        )
        legend.pack(fill=tk.X, pady=(0, 4))

    def _build_controls(self, parent: ttk.Frame) -> None:
        self.slider_vars = {
            prefix + key: tk.DoubleVar(value=default)
            for prefix in ARM_PREFIXES
            for key, default in ARM_SLIDER_DEFAULTS.items()
        }

        ttk.Checkbutton(
            parent,
            text="Master Engage (Both Arms, All Axes)",
            variable=self.master_engage_var,
            command=self._on_master_engage_changed,
        ).pack(anchor="w", pady=(0, 4))

        arms = ttk.Frame(parent)
        arms.pack(fill=tk.X, pady=2)
        arms.grid_columnconfigure(0, weight=1, uniform="arm")
        arms.grid_columnconfigure(1, weight=1, uniform="arm")

        row_defs = [
            ("Z", "m1", "m1_pos_deg", -90.0, 90.0, "m1_vel", 0.1, 7.5),
            ("Shoulder X", "sh_x", "sh_x_deg", -60.0, 60.0, "sh_vel", 0.1, 5.0),
            ("Shoulder Y", "sh_y", "sh_y_deg", -90.0, 90.0, "sh_vel", 0.1, 5.0),
            ("Elbow X", "el_x", "el_x_deg", -60.0, 60.0, "el_vel", 0.32, 960.0),
            ("Elbow Y", "el_y", "el_y_deg", 0.0, 100.0, "el_vel", 0.32, 960.0),
            ("Wrist", "m6", "m6_pos_deg", -90.0, 90.0, "m6_vel", 0.1, 5.0),
        ]

        for col, (_tag, title, prefix, offset) in enumerate(ARM_DEFS):
            box = ttk.LabelFrame(arms, text=title, padding=4)
            box.grid(row=0, column=col, sticky="nsew", padx=4)
            box.grid_columnconfigure(7, weight=1)

            ttk.Checkbutton(
                box,
                text="Engage this arm",
                variable=self.arm_engage_vars[prefix],
                command=lambda p=prefix: self._on_arm_engage_changed(p),
            ).grid(row=0, column=0, columnspan=8, sticky="w", pady=(0, 4))

            headers = ["Motor", "Axis", "On", "Position", "Velocity", "Pos", "Vel", "Pos / Temp / Torque"]
            for c, text in enumerate(headers):
                ttk.Label(box, text=text).grid(row=1, column=c, sticky="w", padx=2)

            for r, (axis, engage_key, pos_key, pos_lo, pos_hi, vel_key, vel_lo, vel_hi) in enumerate(row_defs, start=2):
                motor_num = (r - 2) + 1 + offset
                ttk.Label(box, text=f"M{motor_num}").grid(row=r, column=0, sticky="w", padx=2)
                ttk.Label(box, text=axis).grid(row=r, column=1, sticky="w", padx=2)
                ttk.Checkbutton(
                    box,
                    variable=self.axis_engage_vars[prefix + engage_key],
                    command=self._on_axis_engage_changed,
                ).grid(row=r, column=2, sticky="w")

                tk.Scale(
                    box,
                    variable=self.slider_vars[prefix + pos_key],
                    from_=pos_lo,
                    to=pos_hi,
                    orient=tk.HORIZONTAL,
                    resolution=0.1,
                    length=120,
                    command=self._on_control_changed,
                ).grid(row=r, column=3, padx=2, sticky="w")

                tk.Scale(
                    box,
                    variable=self.slider_vars[prefix + vel_key],
                    from_=vel_lo,
                    to=vel_hi,
                    orient=tk.HORIZONTAL,
                    resolution=0.1,
                    length=110,
                    command=self._on_control_changed,
                ).grid(row=r, column=4, padx=2, sticky="w")

                ttk.Label(box, textvariable=self.slider_vars[prefix + pos_key], width=6).grid(row=r, column=5, sticky="w", padx=2)
                ttk.Label(box, textvariable=self.slider_vars[prefix + vel_key], width=6).grid(row=r, column=6, sticky="w", padx=2)

                graph_host = ttk.Frame(box)
                graph_host.grid(row=r, column=7, sticky="ew", padx=(4, 2), pady=1)
                self.row_graph_hosts[motor_num] = graph_host

        btns = ttk.Frame(parent)
        btns.pack(fill=tk.X, pady=(6, 2))
        ttk.Button(btns, text="Center Pose (Both)", command=self._center_pose).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Copy L -> R", command=lambda: self._copy_arm_pose("", "r_")).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Copy R -> L", command=lambda: self._copy_arm_pose("r_", "")).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="USB Stop", command=self._usb_stop).pack(side=tk.LEFT, padx=10)
        ttk.Button(btns, text="USB Ping", command=lambda: self._send_line("USBPING")).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Timeline Editor", command=self._open_timeline_editor).pack(side=tk.LEFT, padx=10)
        ttk.Button(btns, text="Camera Arm Tracker", command=self._open_camera_tracker).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Simulator", command=self._open_simulator).pack(side=tk.LEFT, padx=4)
        self.record_btn = tk.Button(btns, text="\u25cf Record", fg="#c00000", command=self._toggle_recording)
        self.record_btn.pack(side=tk.LEFT, padx=(10, 4))
        ttk.Button(btns, text="Takes", command=self._open_take_editor).pack(side=tk.LEFT, padx=4)
        self.record_status_var = tk.StringVar(value="")
        ttk.Label(btns, textvariable=self.record_status_var, foreground="#c00000").pack(side=tk.LEFT, padx=4)
        ttk.Label(btns, textvariable=self.timeline_status_var, foreground="#1d3557").pack(side=tk.LEFT, padx=8)

    def _build_graphs(self, parent: ttk.Frame) -> None:
        # Per-row mini charts so each motor control row shares the same y-level as its graphs.
        self.detail_plots = {}
        self.graph_canvases = []

        for m in range(1, NUM_MOTORS + 1):
            c = MOTOR_COLORS[m]
            host = self.row_graph_hosts.get(m)
            if host is None:
                continue

            fig = Figure(figsize=(3.6, 0.9), dpi=100)

            ax_pos = fig.add_subplot(1, 3, 1)
            ax_temp = fig.add_subplot(1, 3, 2)
            ax_torque = fig.add_subplot(1, 3, 3)

            if m in (1, 7):
                ax_pos.set_title("Pos", fontsize=8)
                ax_temp.set_title("Temp", fontsize=8)
                ax_torque.set_title("Torque", fontsize=8)

            ax_pos.set_xlim(0, self.history_len)
            ax_temp.set_xlim(0, self.history_len)
            ax_torque.set_xlim(0, self.history_len)

            ax_pos.set_ylim(POSITION_Y_MIN, POSITION_Y_MAX)
            ax_temp.set_ylim(TEMP_Y_MIN, TEMP_Y_MAX)
            ax_torque.set_ylim(TORQUE_Y_MIN, TORQUE_Y_MAX)

            ax_pos.set_autoscale_on(False)
            ax_temp.set_autoscale_on(False)
            ax_torque.set_autoscale_on(False)

            ax_pos.tick_params(axis="both", labelsize=7)
            ax_temp.tick_params(axis="both", labelsize=7)
            ax_torque.tick_params(axis="both", labelsize=7)

            ax_pos.set_yticks([])
            ax_temp.set_yticks([])
            ax_torque.set_yticks([])
            ax_pos.set_xticks([])
            ax_temp.set_xticks([])
            ax_torque.set_xticks([])

            ax_temp.axhline(TEMP_WARN_C, color="#f4a261", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_temp.axhline(TEMP_CRIT_C, color="#d62828", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(TORQUE_WARN_ABS, color="#f4a261", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(-TORQUE_WARN_ABS, color="#f4a261", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(TORQUE_CRIT_ABS, color="#d62828", linestyle="--", linewidth=0.8, alpha=0.8)
            ax_torque.axhline(-TORQUE_CRIT_ABS, color="#d62828", linestyle="--", linewidth=0.8, alpha=0.8)

            (pos_line,) = ax_pos.plot([], [], color=c, linewidth=1.0)
            (temp_line,) = ax_temp.plot([], [], color=c, linewidth=1.0)
            (fet_temp_line,) = ax_temp.plot([], [], color=c, linestyle="--", alpha=0.85, linewidth=1.0)
            (torque_line,) = ax_torque.plot([], [], color=c, linewidth=1.0)

            self.detail_plots[m] = {
                "ax_pos": ax_pos,
                "ax_temp": ax_temp,
                "ax_torque": ax_torque,
                "pos_line": pos_line,
                "temp_line": temp_line,
                "fet_temp_line": fet_temp_line,
                "torque_line": torque_line,
                "canvas": None,
            }

            fig.tight_layout(pad=0.5, w_pad=0.5)
            canvas = FigureCanvasTkAgg(fig, master=host)
            canvas.get_tk_widget().pack(fill=tk.X, expand=True)
            self.detail_plots[m]["canvas"] = canvas
            self.graph_canvases.append(canvas)

    @staticmethod
    def _port_kind(p) -> str:
        """Teensy / CAN adapter (fdcanusb) / other, from USB IDs and descriptions."""
        text = f"{p.description or ''} {p.manufacturer or ''} {p.product or ''} {p.hwid or ''}".lower()
        if getattr(p, "vid", None) == 0x16C0 or "teensy" in text or "pjrc" in text:
            return "Teensy"
        if "fdcanusb" in text or "mjbots" in text:
            return "CAN adapter (not for this program)"
        return (p.description or "serial port").strip()

    def _refresh_ports(self, quiet: bool = False) -> None:
        """List ports as 'COM9 — Teensy' and pick the Teensy automatically.

        Called at start-up, by the Refresh button, and every 2 s while disconnected,
        so a Teensy plugged in later is found without pressing anything.
        """
        infos = list(serial.tools.list_ports.comports())
        rank = {"Teensy": 0}
        infos.sort(key=lambda p: (rank.get(self._port_kind(p), 2 if "CAN adapter" in self._port_kind(p) else 1), p.device))
        labels = [f"{p.device} — {self._port_kind(p)}" for p in infos]
        self.port_combo["values"] = labels
        current = self.port_var.get()
        teensy = [lab for lab in labels if lab.endswith("— Teensy")]
        if teensy and current not in teensy:
            self.port_var.set(teensy[0])          # always prefer a Teensy
        elif labels and current not in labels:
            self.port_var.set(labels[0])
        elif not labels:
            self.port_var.set("")

    def _auto_refresh_ports(self) -> None:
        try:
            if self.serial_port is None:
                self._refresh_ports(quiet=True)
        except Exception:
            pass
        self.root.after(2000, self._auto_refresh_ports)

    def _toggle_connection(self) -> None:
        if self.serial_port is None:
            self._connect()
        else:
            self._disconnect()

    def _connect(self) -> None:
        port = self.port_var.get().split(" — ")[0].strip()
        if not port:
            messagebox.showerror("Port Error", "Select a serial port first")
            return

        try:
            self.serial_port = serial.Serial(port, self.baud_var.get(), timeout=0.1)
            self.status_var.set(f"Connected: {port}")
            self._log_event("CONN", f"connected port={port} baud={self.baud_var.get()}")
            self.connect_btn.configure(text="Disconnect")
            self.reader_running = True
            self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self.reader_thread.start()
            self._send_line("USBSTREAM 1")
            self._send_line("USBENABLE")
            self._send_engage_mask()
            self.last_send = 0.0
            self.last_enable_refresh = time.time()
            self._control_dirty = True
        except Exception as exc:
            self.serial_port = None
            self._log_event("ERR", f"connect_failed {exc}")
            messagebox.showerror("Connection Error", str(exc))

    def _disconnect(self) -> None:
        self.reader_running = False
        self._log_event("CONN", "disconnect_requested")
        if self.serial_port:
            try:
                self._send_line("USBSTOP")
            except Exception:
                pass
            try:
                self.serial_port.close()
            except Exception:
                pass
        self.serial_port = None
        self.status_var.set("Disconnected")
        self.connect_btn.configure(text="Connect")
        self.last_stat_rx = 0.0
        self._log_event("CONN", "disconnected")

    def _handle_connection_lost(self, reason: str) -> None:
        def finalize_disconnect() -> None:
            if self.serial_port is None and not self.reader_running:
                return

            self.reader_running = False
            if self.serial_port:
                try:
                    self.serial_port.close()
                except Exception:
                    pass

            self.serial_port = None
            self.status_var.set(f"Disconnected: {reason}")
            self.connect_btn.configure(text="Connect")
            self.last_stat_rx = 0.0
            self._log_event("ERR", reason)
            self._log_event("CONN", "disconnected_unexpected")
            self._close_log()

        if threading.current_thread() is threading.main_thread():
            finalize_disconnect()
        else:
            self.root.after(0, finalize_disconnect)

    def _send_line(self, line: str) -> bool:
        if not self.serial_port:
            return False
        try:
            self.serial_port.write((line + "\n").encode("utf-8"))
            if line.startswith("USBCTRL"):
                self.tx_ctrl_count += 1
                self._tx_ctrl_log_counter += 1
                if self._tx_ctrl_log_counter % 20 == 0:
                    self._log_event("TX", line)
            else:
                self.tx_other_count += 1
                self._log_event("TX", line)
            return True
        except Exception as exc:
            self.last_tx_error = str(exc)
            self.last_tx_error_time = time.time()
            self.status_var.set(f"TX error: {exc}")
            self._log_event("ERR", f"tx_failed line={line} err={exc}")
            self._handle_connection_lost(f"connection_lost tx_error={exc}")
            return False

    def _center_pose(self) -> None:
        if self.timeline_playing:
            return
        for prefix in ARM_PREFIXES:
            for key, value in ARM_CENTER_POSE.items():
                self.slider_vars[prefix + key].set(value)
        self._control_dirty = True

    # ——— 3D simulator (view only) ———
    def _open_simulator(self) -> None:
        if ArmSimulatorWindow is None:
            messagebox.showerror("Simulator", f"arm_simulator.py could not be loaded:\n{_sim_import_error}")
            return
        sim = getattr(self, "simulator", None)
        if sim is not None and sim.exists():
            sim.lift()
            return
        self.simulator = ArmSimulatorWindow(self.root, self._sim_target_pose, self._sim_actual_pose)

    # ——— Recording (motion_recorder.py) ———
    def _recorded_cmd_pose(self) -> dict:
        """Commanded pose as actually sent: sliders clamped by SAFE_LIMITS."""
        out = {}
        sim_key = {"z": "m1_pos_deg", "sh_x": "sh_x_deg", "sh_y": "sh_y_deg",
                   "el_x": "el_x_deg", "el_y": "el_y_deg", "w": "m6_pos_deg"}
        for tag, pose in self._sim_target_pose().items():
            q = {}
            for k, v in pose.items():
                lim = SAFE_LIMITS.get(sim_key.get(k, ""))
                q[k] = round(max(lim[0], min(lim[1], v)) if lim else v, 3)
            out[tag] = q
        return out

    def _get_recorder(self):
        if motion_recorder is None:
            messagebox.showerror("Recorder", f"motion_recorder.py could not be loaded:\n{_rec_import_error}")
            return None
        if getattr(self, "recorder", None) is None:
            self.recorder = motion_recorder.MotionRecorder(self.root, self._recorded_cmd_pose, self._sim_actual_pose)
        return self.recorder

    def _toggle_recording(self) -> None:
        rec = self._get_recorder()
        if rec is None:
            return
        if not rec.recording:
            rec.start()
            self.record_btn.configure(text="\u25a0 Stop recording", bg="#ffdddd")
            self._update_record_status()
            return
        self.record_btn.configure(text="\u25cf Record", bg=self.root.cget("bg"))
        self.record_status_var.set("")
        take = rec.stop(ask_name=True)
        if take is not None:
            self._log_event("REC", f"take_saved name={take.name} frames={len(take.frames)}")
            self._open_take_editor(take)

    def _update_record_status(self) -> None:
        rec = getattr(self, "recorder", None)
        if rec is None or not rec.recording:
            return
        n = len(rec.take.frames) if rec.take else 0
        self.record_status_var.set(f"REC {rec.elapsed():5.1f} s  ({n} frames)")
        self.root.after(250, self._update_record_status)

    def _record_camera_frame(self, frame) -> None:
        rec = getattr(self, "recorder", None)
        if rec is not None and rec.recording:
            rec.feed_camera(frame)

    def _open_take_editor(self, take=None) -> None:
        if motion_recorder is None:
            messagebox.showerror("Takes", f"motion_recorder.py could not be loaded:\n{_rec_import_error}")
            return
        ed = getattr(self, "take_editor", None)
        try:
            alive = ed is not None and bool(ed.win.winfo_exists())
        except Exception:
            alive = False
        if not alive:
            self.take_editor = motion_recorder.TakeEditor(self)
        else:
            ed.win.deiconify()
            ed.win.lift()
            ed.refresh_list()
        if take is not None:
            self.take_editor.open_take(take)

    def _sim_target_pose(self) -> dict:
        out = {}
        for tag, _title, prefix, _offset in ARM_DEFS:
            v = lambda key, p=prefix: float(self.slider_vars[p + key].get())
            out[tag] = {
                "z": v("m1_pos_deg"),
                "sh_x": v("sh_x_deg"),
                "sh_y": v("sh_y_deg"),
                "el_x": v("el_x_deg"),
                "el_y": v("el_y_deg"),
                "w": v("m6_pos_deg"),
            }
        return out

    def _sim_actual_pose(self):
        # Actual pose from telemetry (rev -> deg). None when telemetry is stale.
        if self.serial_port is None or self.last_stat_rx <= 0 or (time.time() - self.last_stat_rx) > 1.5:
            return None
        L = self.latest
        out = {}
        for tag, _title, _prefix, offset in ARM_DEFS:
            bus_key = "bus1" if offset == 0 else "bus2"
            if int(L.get(bus_key, 1)) == 0:
                continue
            d = lambda n, o=offset: float(L.get(f"m{n + o}_pos", 0.0)) * 360.0
            out[tag] = {"z": d(1), "sh_x": d(2), "sh_y": d(3), "el_x": d(4), "el_y": d(5), "w": d(6)}
        return out or None

    def _copy_arm_pose(self, src_prefix: str, dst_prefix: str) -> None:
        if self.timeline_playing:
            return
        for key in ARM_SLIDER_DEFAULTS:
            self.slider_vars[dst_prefix + key].set(self.slider_vars[src_prefix + key].get())
        self._control_dirty = True

    def _on_control_changed(self, _value: str = "") -> None:
        if self.timeline_playing:
            return
        self._control_dirty = True

    def _open_timeline_editor(self) -> None:
        if self.timeline_window is not None and self.timeline_window.winfo_exists():
            self.timeline_window.deiconify()
            self.timeline_window.lift()
            self.timeline_window.focus_force()
            self._refresh_keyframe_list()
            return

        self.timeline_window = tk.Toplevel(self.root)
        self.timeline_window.title("GF3 Timeline Editor")
        self.timeline_window.geometry("1100x420")

        container = ttk.Frame(self.timeline_window, padding=8)
        container.pack(fill=tk.BOTH, expand=True)

        row1 = ttk.Frame(container)
        row1.pack(fill=tk.X)
        ttk.Label(row1, text="Time (s)").pack(side=tk.LEFT)
        ttk.Entry(row1, textvariable=self.timeline_time_var, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Add Current", command=self._add_keyframe_current).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Update Selected", command=self._update_selected_keyframe_current).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Delete Selected", command=self._delete_selected_keyframe).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Clear", command=self._clear_keyframes).pack(side=tk.LEFT, padx=4)

        row2 = ttk.Frame(container)
        row2.pack(fill=tk.X, pady=6)
        ttk.Button(row2, text="Play", command=self._play_timeline).pack(side=tk.LEFT, padx=4)
        ttk.Button(row2, text="Pause", command=self._pause_timeline).pack(side=tk.LEFT, padx=4)
        ttk.Button(row2, text="Stop", command=self._stop_timeline).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(row2, text="Loop", variable=self.timeline_loop_var).pack(side=tk.LEFT, padx=8)
        ttk.Button(row2, text="Apply Selected Pose", command=self._apply_selected_keyframe_pose).pack(side=tk.LEFT, padx=8)
        ttk.Button(row2, text="Set Selected Time <- Scrub", command=self._set_selected_time_from_scrub).pack(side=tk.LEFT, padx=8)
        ttk.Label(row2, textvariable=self.timeline_status_var, foreground="#1d3557").pack(side=tk.LEFT, padx=12)

        row3 = ttk.Frame(container)
        row3.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(row3, text="Scrub (s)").pack(side=tk.LEFT)
        self.timeline_scrub_scale = tk.Scale(
            row3,
            variable=self.timeline_scrub_var,
            from_=0.0,
            to=1.0,
            orient=tk.HORIZONTAL,
            resolution=0.01,
            length=560,
            command=self._on_timeline_scrub_changed,
        )
        self.timeline_scrub_scale.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
        ttk.Label(row3, textvariable=self.timeline_scrub_var, width=8).pack(side=tk.LEFT)

        self.timeline_listbox = tk.Listbox(container, height=14)
        self.timeline_listbox.pack(fill=tk.BOTH, expand=True)
        self.timeline_listbox.bind("<<ListboxSelect>>", self._on_select_keyframe)
        self.timeline_listbox.bind("<ButtonPress-1>", self._on_timeline_drag_start)
        self.timeline_listbox.bind("<B1-Motion>", self._on_timeline_drag_motion)
        self.timeline_listbox.bind("<ButtonRelease-1>", self._on_timeline_drag_release)

        self.timeline_window.protocol("WM_DELETE_WINDOW", self._close_timeline_editor)
        self._refresh_keyframe_list()
        self._update_timeline_scrub_range()

    def _close_timeline_editor(self) -> None:
        if self.timeline_window is not None and self.timeline_window.winfo_exists():
            self.timeline_window.destroy()
        self.timeline_window = None
        self.timeline_listbox = None

    def _on_select_keyframe(self, _event=None) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            t_sel = float(self.timeline_keyframes[idx]["t"])
            self.timeline_time_var.set(t_sel)
            self._set_timeline_scrub_time(t_sel)

    def _on_timeline_drag_start(self, event) -> None:
        if self.timeline_listbox is None:
            return
        idx = self.timeline_listbox.nearest(event.y)
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_drag_from_idx = idx
            self._set_drag_insertion_guide(idx)

    def _on_timeline_drag_motion(self, event) -> None:
        if self.timeline_listbox is None:
            return
        idx = self.timeline_listbox.nearest(event.y)
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_listbox.selection_clear(0, tk.END)
            self.timeline_listbox.selection_set(idx)
            self.timeline_listbox.activate(idx)
            self._set_drag_insertion_guide(idx)

    def _on_timeline_drag_release(self, event) -> None:
        if self.timeline_listbox is None:
            self.timeline_drag_from_idx = None
            self.timeline_drag_target_idx = None
            return

        from_idx = self.timeline_drag_from_idx
        self.timeline_drag_from_idx = None
        self._clear_drag_insertion_guide()
        if from_idx is None:
            return

        to_idx = self.timeline_listbox.nearest(event.y)
        if to_idx < 0:
            to_idx = 0
        if to_idx >= len(self.timeline_keyframes):
            to_idx = len(self.timeline_keyframes) - 1

        self._reorder_keyframe(from_idx, to_idx)

    def _clear_drag_insertion_guide(self) -> None:
        if self.timeline_listbox is None:
            return
        if self.timeline_drag_target_idx is None:
            return
        try:
            self.timeline_listbox.itemconfig(self.timeline_drag_target_idx, background="", foreground="")
        except Exception:
            pass
        self.timeline_drag_target_idx = None

    def _set_drag_insertion_guide(self, idx: int) -> None:
        if self.timeline_listbox is None:
            return
        if idx == self.timeline_drag_target_idx:
            return
        self._clear_drag_insertion_guide()
        try:
            self.timeline_listbox.itemconfig(idx, background="#d9edf7", foreground="#0b3d5b")
            self.timeline_drag_target_idx = idx
        except Exception:
            self.timeline_drag_target_idx = None

    def _reorder_keyframe(self, from_idx: int, to_idx: int) -> None:
        if from_idx == to_idx:
            return
        if not (0 <= from_idx < len(self.timeline_keyframes)):
            return
        if not (0 <= to_idx < len(self.timeline_keyframes)):
            return

        # Keep the existing time grid but move poses/order by drag-and-drop.
        time_grid = [float(kf["t"]) for kf in self.timeline_keyframes]
        moved = self.timeline_keyframes.pop(from_idx)
        self.timeline_keyframes.insert(to_idx, moved)
        for i, kf in enumerate(self.timeline_keyframes):
            kf["t"] = time_grid[i]

        self._refresh_keyframe_list()
        if self.timeline_listbox is not None:
            self.timeline_listbox.selection_clear(0, tk.END)
            self.timeline_listbox.selection_set(to_idx)
            self.timeline_listbox.activate(to_idx)
        self.timeline_status_var.set(f"Timeline: moved keyframe {from_idx} -> {to_idx}")

    def _capture_pose(self) -> dict:
        # Both arms: left keys as before, right keys with "r_" prefix.
        return {key: var.get() for key, var in self.slider_vars.items()}

    def _apply_pose(self, pose: dict) -> None:
        for key, value in pose.items():
            if key in self.slider_vars:
                self.slider_vars[key].set(value)
        self._control_dirty = True

    def _refresh_keyframe_list(self) -> None:
        if self.timeline_listbox is None:
            return
        self.timeline_listbox.delete(0, tk.END)
        for idx, kf in enumerate(self.timeline_keyframes):
            pose = kf["pose"]
            parts = []
            for tag, _title, prefix, _offset in ARM_DEFS:
                g = lambda k, p=prefix: float(pose.get(p + k, 0.0))
                parts.append(
                    f"{tag}: z={g('m1_pos_deg'):+.0f} sh=({g('sh_x_deg'):+.0f},{g('sh_y_deg'):+.0f}) "
                    f"el=({g('el_x_deg'):+.0f},{g('el_y_deg'):+.0f}) w={g('m6_pos_deg'):+.0f}"
                )
            self.timeline_listbox.insert(tk.END, f"{idx:02d}  t={kf['t']:.2f}s  " + "  |  ".join(parts))
        self._clear_drag_insertion_guide()
        self._update_timeline_scrub_range()

    def _add_keyframe_current(self) -> None:
        t = max(0.0, float(self.timeline_time_var.get()))
        pose = self._capture_pose()
        self.timeline_keyframes.append({"t": t, "pose": pose})
        self.timeline_keyframes.sort(key=lambda x: x["t"])
        self._refresh_keyframe_list()
        self.timeline_status_var.set(f"Timeline: {len(self.timeline_keyframes)} keyframes")
        self._set_timeline_scrub_time(t)

    def _update_selected_keyframe_current(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_keyframes[idx]["t"] = max(0.0, float(self.timeline_time_var.get()))
            self.timeline_keyframes[idx]["pose"] = self._capture_pose()
            self._normalize_keyframe_times(refresh_ui=True)
            self.timeline_status_var.set(f"Timeline: updated keyframe {idx}")

    def _delete_selected_keyframe(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_keyframes.pop(idx)
            self._refresh_keyframe_list()
            self.timeline_status_var.set(f"Timeline: {len(self.timeline_keyframes)} keyframes")

    def _clear_keyframes(self) -> None:
        self._stop_timeline()
        self.timeline_keyframes.clear()
        self._refresh_keyframe_list()
        self._set_timeline_scrub_time(0.0)
        self.timeline_status_var.set("Timeline: cleared")

    def _apply_selected_keyframe_pose(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self._apply_pose(self.timeline_keyframes[idx]["pose"])
            self.timeline_status_var.set(f"Timeline: applied keyframe {idx}")

    def _play_timeline(self) -> None:
        if len(self.timeline_keyframes) < 2:
            self.timeline_status_var.set("Timeline: need >=2 keyframes")
            return
        self._normalize_keyframe_times()
        if self.timeline_paused:
            self.timeline_start_wall = time.time() - self.timeline_elapsed_at_pause
        else:
            self.timeline_start_wall = time.time()
            self.timeline_elapsed_at_pause = 0.0
        self.timeline_playing = True
        self.timeline_paused = False
        self.timeline_status_var.set("Timeline: playing")

    def _pause_timeline(self) -> None:
        if not self.timeline_playing:
            return
        self.timeline_elapsed_at_pause = max(0.0, time.time() - self.timeline_start_wall)
        self.timeline_playing = False
        self.timeline_paused = True
        self.timeline_status_var.set(f"Timeline: paused @ {self.timeline_elapsed_at_pause:.2f}s")

    def _stop_timeline(self) -> None:
        self.timeline_playing = False
        self.timeline_paused = False
        self.timeline_elapsed_at_pause = 0.0
        self._set_timeline_scrub_time(0.0)
        self.timeline_status_var.set("Timeline: stopped")

    def _interpolate_pose(self, a: dict, b: dict, alpha: float) -> dict:
        out = {}
        for key in a:
            if key in b:
                out[key] = a[key] + (b[key] - a[key]) * alpha
            else:
                out[key] = a[key]
        return out

    def _normalize_keyframe_times(self, refresh_ui: bool = True) -> None:
        if not self.timeline_keyframes:
            return
        self.timeline_keyframes.sort(key=lambda x: x["t"])
        min_step = 0.01
        prev_t = float(self.timeline_keyframes[0]["t"])
        self.timeline_keyframes[0]["t"] = max(0.0, prev_t)
        for i in range(1, len(self.timeline_keyframes)):
            t = max(0.0, float(self.timeline_keyframes[i]["t"]))
            if t <= prev_t:
                t = prev_t + min_step
            self.timeline_keyframes[i]["t"] = t
            prev_t = t
        if refresh_ui:
            self._refresh_keyframe_list()

    def _pose_at_time(self, t: float):
        if not self.timeline_keyframes:
            return None
        if len(self.timeline_keyframes) == 1:
            return self.timeline_keyframes[0]["pose"]

        if t <= self.timeline_keyframes[0]["t"]:
            return self.timeline_keyframes[0]["pose"]
        if t >= self.timeline_keyframes[-1]["t"]:
            return self.timeline_keyframes[-1]["pose"]

        left = self.timeline_keyframes[0]
        right = self.timeline_keyframes[-1]
        for i in range(len(self.timeline_keyframes) - 1):
            a = self.timeline_keyframes[i]
            b = self.timeline_keyframes[i + 1]
            if t <= b["t"]:
                left, right = a, b
                break

        dt = max(1e-6, right["t"] - left["t"])
        alpha = min(1.0, max(0.0, (t - left["t"]) / dt))
        return self._interpolate_pose(left["pose"], right["pose"], alpha)

    def _update_timeline_scrub_range(self) -> None:
        if self.timeline_scrub_scale is None:
            return
        t_end = max((float(kf["t"]) for kf in self.timeline_keyframes), default=1.0)
        t_end = max(1.0, float(t_end))
        self.timeline_scrub_scale.configure(to=t_end)

    def _set_timeline_scrub_time(self, t: float) -> None:
        self._timeline_scrub_internal_update = True
        try:
            self.timeline_scrub_var.set(max(0.0, t))
        finally:
            self._timeline_scrub_internal_update = False

    def _on_timeline_scrub_changed(self, value: str) -> None:
        if self._timeline_scrub_internal_update:
            return
        if not self.timeline_keyframes:
            return
        try:
            t = max(0.0, float(value))
        except ValueError:
            return

        t_end = self.timeline_keyframes[-1]["t"]
        if t_end > 0.0:
            t = min(t, t_end)

        self.timeline_time_var.set(t)
        pose = self._pose_at_time(t)
        if pose is not None:
            self._apply_pose(pose)

        if self.timeline_playing:
            self.timeline_start_wall = time.time() - t
        elif self.timeline_paused:
            self.timeline_elapsed_at_pause = t

        self.timeline_status_var.set(f"Timeline: scrub t={t:.2f}s")

    def _set_selected_time_from_scrub(self) -> None:
        if self.timeline_listbox is None:
            return
        sel = self.timeline_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.timeline_keyframes):
            self.timeline_keyframes[idx]["t"] = max(0.0, float(self.timeline_scrub_var.get()))
            self._normalize_keyframe_times(refresh_ui=True)
            self.timeline_status_var.set(f"Timeline: moved keyframe {idx} to t={self.timeline_scrub_var.get():.2f}s")

    def _update_timeline_playback(self) -> None:
        if not self.timeline_playing or len(self.timeline_keyframes) < 2:
            return

        elapsed = max(0.0, time.time() - self.timeline_start_wall)
        t_end = self.timeline_keyframes[-1]["t"]
        if t_end <= 0.0:
            self._apply_pose(self.timeline_keyframes[-1]["pose"])
            self._stop_timeline()
            return

        t = elapsed
        if elapsed > t_end:
            if self.timeline_loop_var.get():
                t = elapsed % t_end
            else:
                self._apply_pose(self.timeline_keyframes[-1]["pose"])
                self._stop_timeline()
                return

        left = self.timeline_keyframes[0]
        right = self.timeline_keyframes[-1]
        for i in range(len(self.timeline_keyframes) - 1):
            a = self.timeline_keyframes[i]
            b = self.timeline_keyframes[i + 1]
            if a["t"] <= t <= b["t"]:
                left, right = a, b
                break

        dt = max(1e-6, right["t"] - left["t"])
        alpha = (t - left["t"]) / dt
        alpha = min(1.0, max(0.0, alpha))
        pose = self._interpolate_pose(left["pose"], right["pose"], alpha)
        self._apply_pose(pose)
        self._set_timeline_scrub_time(t)
        self.timeline_status_var.set(f"Timeline: playing t={t:.2f}/{t_end:.2f}s")

    def _open_camera_tracker(self) -> None:
        global cv2, mp, _cv2_import_error, _mp_import_error

        # Re-try imports at click time so users can install deps without restarting the app.
        if cv2 is None:
            try:
                cv2 = importlib.import_module("cv2")
                _cv2_import_error = None
            except Exception as exc:
                _cv2_import_error = exc

        if mp is None:
            try:
                mp = importlib.import_module("mediapipe")
                _mp_import_error = None
            except Exception as exc:
                _mp_import_error = exc

        if cv2 is None or (mp is None and self.camera_source_var.get() == "Webcam"):
            details = []
            details.append(f"Python: {sys.executable}")
            if _cv2_import_error is not None:
                details.append(f"cv2 import error: {_cv2_import_error}")
            if _mp_import_error is not None:
                details.append(f"mediapipe import error: {_mp_import_error}")

            messagebox.showerror(
                "Camera Dependency Missing",
                "Install dependencies first:\n\n"
                "pip install opencv-python mediapipe\n\n"
                + "\n".join(details),
            )
            return

        if self.camera_window is not None and self.camera_window.winfo_exists():
            self.camera_window.deiconify()
            self.camera_window.lift()
            self.camera_window.focus_force()
            return

        self.camera_window = tk.Toplevel(self.root)
        self.camera_window.title("GF3 Camera Arm Tracker")
        self.camera_window.geometry("900x560")

        container = ttk.Frame(self.camera_window, padding=8)
        container.pack(fill=tk.BOTH, expand=True)

        row1 = ttk.Frame(container)
        row1.pack(fill=tk.X)
        ttk.Button(row1, text="Start Camera", command=self._start_camera_tracker).pack(side=tk.LEFT, padx=4)
        ttk.Button(row1, text="Stop Camera", command=self._stop_camera_tracker).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(
            row1,
            text="Apply To Robot",
            variable=self.camera_apply_var,
            command=self._on_camera_apply_toggled,
        ).pack(side=tk.LEFT, padx=8)
        ttk.Checkbutton(
            row1,
            text="Mirror",
            variable=self.camera_mirror_var,
            command=self._on_camera_mirror_toggled,
        ).pack(side=tk.LEFT, padx=8)
        ttk.Checkbutton(
            row1,
            text="Debug Overlay",
            variable=self.camera_overlay_var,
            command=self._on_camera_overlay_toggled,
        ).pack(side=tk.LEFT, padx=8)
        ttk.Button(row1, text="Calibrate T-pose", command=self._calibrate_camera_tpose).pack(side=tk.LEFT, padx=8)
        ttk.Label(row1, text="Source").pack(side=tk.LEFT, padx=(12, 2))
        ttk.Combobox(
            row1,
            textvariable=self.camera_source_var,
            values=("BodyTracker3D", "Webcam"),
            width=14,
            state="readonly",
        ).pack(side=tk.LEFT)
        ttk.Label(row1, text="Drive arm").pack(side=tk.LEFT, padx=(12, 2))
        ttk.Combobox(
            row1,
            textvariable=self.camera_target_var,
            values=("L", "R", "LR"),
            width=4,
            state="readonly",
        ).pack(side=tk.LEFT)

        row_follow = ttk.Frame(container)
        row_follow.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(row_follow, text="Follow camera:").pack(side=tk.LEFT)
        for key, label in (("shoulder", "Shoulder (M1, Sh X, Sh Y)"), ("elbow", "Elbow (El X, El Y)"),
                           ("wrist", "Wrist (M6)")):
            ttk.Checkbutton(row_follow, text=label, variable=self.camera_follow[key]).pack(side=tk.LEFT, padx=6)
        ttk.Label(row_follow, text="(unticked = hold the slider value)", foreground="#666").pack(side=tk.LEFT, padx=6)
        ttk.Label(row_follow, text="Wrist from").pack(side=tk.LEFT, padx=(12, 2))
        ttk.Combobox(row_follow, textvariable=self.wrist_source_var, values=("Bend as seen", "Side tilt (3D)"),
                     width=14, state="readonly").pack(side=tk.LEFT)

        row2 = ttk.Frame(container)
        row2.pack(fill=tk.X, pady=(10, 0))
        ttk.Label(row2, text="Smoothing").pack(side=tk.LEFT)
        tk.Scale(
            row2,
            variable=self.camera_smoothing_var,
            from_=0.0,
            to=0.95,
            resolution=0.01,
            orient=tk.HORIZONTAL,
            length=240,
            command=self._on_camera_smoothing_changed,
        ).pack(side=tk.LEFT, padx=8)

        row3 = ttk.Frame(container)
        row3.pack(fill=tk.X, pady=(10, 0))
        ttk.Label(row3, textvariable=self.camera_status_var, foreground="#1d3557").pack(side=tk.LEFT)

        map_box = ttk.LabelFrame(container, text="Camera Mapping Ranges", padding=8)
        map_box.pack(fill=tk.X, pady=(10, 0))

        ttk.Label(map_box, text="Axis").grid(row=0, column=0, sticky="w", padx=4)
        ttk.Label(map_box, text="Min").grid(row=0, column=1, sticky="w", padx=4)
        ttk.Label(map_box, text="Max").grid(row=0, column=2, sticky="w", padx=4)

        axis_rows = [
            ("M1", "m1_min", "m1_max"),
            ("Shoulder X", "sh_x_min", "sh_x_max"),
            ("Shoulder Y", "sh_y_min", "sh_y_max"),
            ("Elbow X", "el_x_min", "el_x_max"),
            ("Elbow Y", "el_y_min", "el_y_max"),
            ("M6", "m6_min", "m6_max"),
        ]
        for r, (label, min_key, max_key) in enumerate(axis_rows, start=1):
            ttk.Label(map_box, text=label).grid(row=r, column=0, sticky="w", padx=4, pady=2)
            ttk.Entry(map_box, textvariable=self.camera_map_vars[min_key], width=8).grid(row=r, column=1, sticky="w", padx=4, pady=2)
            ttk.Entry(map_box, textvariable=self.camera_map_vars[max_key], width=8).grid(row=r, column=2, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Sh Z Offset").grid(row=1, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_z_offset"], width=8).grid(row=1, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Sh Y In Min").grid(row=2, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_y_in_min"], width=8).grid(row=2, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Sh Y In Max").grid(row=3, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_y_in_max"], width=8).grid(row=3, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Wrist Gain").grid(row=4, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["wrist_gain"], width=8).grid(row=4, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="EL_X Scale").grid(row=5, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["el_x_scale"], width=8).grid(row=5, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="SH_X Deadband").grid(row=6, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_x_deadband"], width=8).grid(row=6, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="SH_X Scale").grid(row=7, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_x_tanh_scale"], width=8).grid(row=7, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Sh Y In Zero").grid(row=8, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_y_in_zero"], width=8).grid(row=8, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Sh Z Gain").grid(row=9, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_z_gain"], width=8).grid(row=9, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Sh Z Max deg/s").grid(row=10, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_z_rate"], width=8).grid(row=10, column=4, sticky="w", padx=4, pady=2)

        ttk.Label(map_box, text="Sh Z Allow Back").grid(row=11, column=3, sticky="w", padx=(16, 4), pady=2)
        ttk.Entry(map_box, textvariable=self.camera_map_vars["sh_z_allow_back"], width=8).grid(row=11, column=4, sticky="w", padx=4, pady=2)

        row4 = ttk.Frame(container)
        row4.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        debug_box = tk.Text(row4, height=7, width=72)
        debug_box.pack(fill=tk.BOTH, expand=True)
        debug_box.insert("1.0", self.camera_debug_var.get())
        debug_box.configure(state=tk.DISABLED)
        self.camera_debug_text = debug_box

        self.camera_window.protocol("WM_DELETE_WINDOW", self._close_camera_tracker_window)
        self.camera_status_var.set("Camera: ready")

    def _close_camera_tracker_window(self) -> None:
        self._stop_camera_tracker()
        if self.camera_window is not None and self.camera_window.winfo_exists():
            self.camera_window.destroy()
        self.camera_window = None

    def _on_camera_apply_toggled(self) -> None:
        self.camera_apply_enabled = bool(self.camera_apply_var.get())

    def _on_camera_mirror_toggled(self) -> None:
        self.camera_mirror_enabled = bool(self.camera_mirror_var.get())

    def _on_camera_overlay_toggled(self) -> None:
        self.camera_overlay_enabled = bool(self.camera_overlay_var.get())

    def _on_camera_smoothing_changed(self, _value: str = "") -> None:
        self.camera_smoothing = max(0.0, min(0.95, float(self.camera_smoothing_var.get())))

    def _start_camera_tracker(self) -> None:
        if self.camera_running:
            return
        self.camera_apply_enabled = bool(self.camera_apply_var.get())
        self.camera_mirror_enabled = bool(self.camera_mirror_var.get())
        self.camera_overlay_enabled = bool(self.camera_overlay_var.get())
        self.camera_smoothing = max(0.0, min(0.95, float(self.camera_smoothing_var.get())))
        self.camera_filtered_angles = {}
        for hist in self.camera_wrist_history.values():
            hist.clear()
        self.camera_m1_state = {}
        for ref in self.camera_swing_ref.values():
            ref["max"] = 0.0
        if self.camera_source_var.get() == "BodyTracker3D":
            loop = self._bt3d_loop
        else:
            if mp is None:
                self.camera_status_var.set("Webcam source needs mediapipe: pip install mediapipe")
                return
            loop = self._camera_loop
        self.camera_running = True
        self.camera_thread = threading.Thread(target=loop, daemon=True)
        self.camera_thread.start()
        self.camera_status_var.set("Camera: starting...")

    def _stop_camera_tracker(self) -> None:
        self.camera_running = False
        self.camera_status_var.set("Camera: stopped")

    def _set_camera_debug_text(self, text: str) -> None:
        self.camera_debug_var.set(text)
        if self.camera_window is None or not self.camera_window.winfo_exists():
            return
        if not hasattr(self, "camera_debug_text") or self.camera_debug_text is None:
            return
        self.camera_debug_text.configure(state=tk.NORMAL)
        self.camera_debug_text.delete("1.0", tk.END)
        self.camera_debug_text.insert("1.0", text)
        self.camera_debug_text.configure(state=tk.DISABLED)

    def _map_value(self, value: float, in_min: float, in_max: float, out_min: float, out_max: float) -> float:
        if abs(in_max - in_min) < 1e-6:
            return 0.5 * (out_min + out_max)
        t = (value - in_min) / (in_max - in_min)
        return out_min + t * (out_max - out_min)

    def _get_map_var(self, key: str, fallback: float) -> float:
        try:
            return float(self.camera_map_vars[key].get())
        except Exception:
            return float(fallback)

    def _ordered_range(self, min_key: str, max_key: str, min_fallback: float, max_fallback: float):
        lo = self._get_map_var(min_key, min_fallback)
        hi = self._get_map_var(max_key, max_fallback)
        if lo <= hi:
            return lo, hi
        return hi, lo

    def _map_camera_angles(self, angles: dict) -> dict:
        # M6/M12 = wrist side-to-side tilt (radial/ulnar deviation, 2026-12-23).
        # 5 deg deadband so a resting hand does not twitch the wrist; then gain, then the M6 range.
        wrist_gain = self._get_map_var("wrist_gain", 8.0)
        # Wrist source: "Bend as seen" = hand-arm bend on screen (default, steadier);
        #               "Side tilt (3D)" = radial/ulnar deviation in the palm plane.
        src_key = "wrist_flex" if self.wrist_source_var.get().startswith("Bend") else "wrist_dev"
        dev = float(angles.get(src_key, 0.0))
        dev = 0.0 if abs(dev) < 5.0 else math.copysign(abs(dev) - 5.0, dev)
        m6_from_wrist_flex = dev * wrist_gain
        shoulder_z_offset_deg = self._get_map_var("sh_z_offset", 0.0)
        shoulder_z_gain = self._get_map_var("sh_z_gain", -1.0)

        m1_min, m1_max = self._ordered_range("m1_min", "m1_max", -90.0, 90.0)
        sh_x_min, sh_x_max = self._ordered_range("sh_x_min", "sh_x_max", -60.0, 60.0)
        sh_y_min, sh_y_max = self._ordered_range("sh_y_min", "sh_y_max", -90.0, 90.0)
        el_x_min, el_x_max = self._ordered_range("el_x_min", "el_x_max", -60.0, 60.0)
        el_y_min, el_y_max = self._ordered_range("el_y_min", "el_y_max", 0.0, 100.0)
        m6_min, m6_max = self._ordered_range("m6_min", "m6_max", -30.0, 30.0)

        sh_y_in_min = self._get_map_var("sh_y_in_min", 20.0)
        sh_y_in_zero = self._get_map_var("sh_y_in_zero", 90.0)
        sh_y_in_max = self._get_map_var("sh_y_in_max", 180.0)
        el_x_scale = max(1.0, abs(self._get_map_var("el_x_scale", 70.0)))
        sh_x_deadband = max(0.0, abs(self._get_map_var("sh_x_deadband", 4.0)))
        sh_x_tanh_scale = max(1.0, abs(self._get_map_var("sh_x_tanh_scale", 35.0)))

        # Remap shoulder_pitch from configurable input range to Shoulder-Y output range.
        # Two pieces so that "arms out" lands exactly on 0:
        # [In Min .. In Zero] -> [Sh Y min .. 0], [In Zero .. In Max] -> [0 .. Sh Y max]
        # Real robot (2026-12-18): Shoulder Y + = arm DOWN, - = arm UP.
        # So In Min = 20 (arm up) -> -90, In Max = 180 (arm down) -> +90.
        pitch = float(angles["shoulder_pitch"])
        if (pitch - sh_y_in_zero) * (sh_y_in_min - sh_y_in_zero) > 0:
            sh_y_from_pitch = self._map_value(pitch, sh_y_in_zero, sh_y_in_min, 0.0, sh_y_min)
        else:
            sh_y_from_pitch = self._map_value(pitch, sh_y_in_zero, sh_y_in_max, 0.0, sh_y_max)

        # Elbow mappings:
        # - el_x <- wrist rotation around lower-arm axis (mapped to -60..60)
        # - el_y <- elbow bend: straight arm (180 deg between upper and lower arm) -> 0,
        #           bent further -> up to 100 (real robot: 0 = straight, 2026-12-23)
        # Soft-saturating map keeps center sensitivity while avoiding hard pinning.
        el_x_center = 0.5 * (el_x_min + el_x_max)
        el_x_half = 0.5 * (el_x_max - el_x_min)
        elbow_x_from_wrist_axis = el_x_center + el_x_half * math.tanh(float(angles["wrist_axis_roll"]) / el_x_scale)
        elbow_y_from_flex = self._map_value(float(angles["elbow_flex"]), 180.0, 0.0, el_y_min, el_y_max)

        # Shoulder X mapping:
        # 1) confidence weighting by elbow bend (less reliable when arm is straight),
        # 2) deadband to suppress jitter around neutral,
        # 3) tanh soft saturation for smooth limits near +/-60.
        sh_x_raw = float(angles["shoulder_x_axial"])
        elbow_flex_deg = float(angles["elbow_flex"])
        sh_x_conf = max(0.0, min(1.0, math.sin(math.radians(elbow_flex_deg))))
        sh_x_weighted = sh_x_raw * sh_x_conf
        if abs(sh_x_weighted) < sh_x_deadband:
            sh_x_db = 0.0
        else:
            sh_x_db = math.copysign(abs(sh_x_weighted) - sh_x_deadband, sh_x_weighted)
        sh_x_center = 0.5 * (sh_x_min + sh_x_max)
        sh_x_half = 0.5 * (sh_x_max - sh_x_min)
        sh_x_mapped = sh_x_center + sh_x_half * math.tanh(sh_x_db / sh_x_tanh_scale)

        return {
            "m1": self._clamp(shoulder_z_gain * angles.get("shoulder_swing", 0.0) + shoulder_z_offset_deg, m1_min, m1_max),
            "sh_x": self._clamp(sh_x_mapped, sh_x_min, sh_x_max),
            "sh_y": self._clamp(sh_y_from_pitch, sh_y_min, sh_y_max),
            "el_x": self._clamp(elbow_x_from_wrist_axis, el_x_min, el_x_max),
            "el_y": self._clamp(elbow_y_from_flex, el_y_min, el_y_max),
            "m6": self._clamp(m6_from_wrist_flex, m6_min, m6_max),
        }

    def _update_camera_debug_ui(self, raw_angles: dict, smooth_angles: dict, mapped: dict) -> None:
        txt = (
            "Raw angles (deg)\n"
            f"  sh_z_axial={raw_angles['shoulder_z_axial']:+6.1f}  sh_x_axial={raw_angles['shoulder_x_axial']:+6.1f}  pitch={raw_angles['shoulder_pitch']:+6.1f}  "
            f"elbow={raw_angles['elbow_flex']:6.1f}  wrist={raw_angles['wrist_flex']:6.1f}  "
            f"w_axis={raw_angles['wrist_axis_roll']:+6.1f}  roll={raw_angles['forearm_roll']:+6.1f}\n"
            "Smoothed angles (deg)\n"
            f"  sh_z_axial={smooth_angles['shoulder_z_axial']:+6.1f}  sh_x_axial={smooth_angles['shoulder_x_axial']:+6.1f}  pitch={smooth_angles['shoulder_pitch']:+6.1f}  "
            f"elbow={smooth_angles['elbow_flex']:6.1f}  wrist={smooth_angles['wrist_flex']:6.1f}  "
            f"w_axis={smooth_angles['wrist_axis_roll']:+6.1f}  roll={smooth_angles['forearm_roll']:+6.1f}\n"
            "Mapped control outputs\n"
            f"  m1={mapped['m1']:+6.1f}  sh_x={mapped['sh_x']:+6.1f}  sh_y={mapped['sh_y']:+6.1f}  "
            f"el_x={mapped['el_x']:+6.1f}  el_y={mapped['el_y']:6.1f}  m6={mapped['m6']:+6.1f}\n"
            f"  smoothing={self.camera_smoothing:.2f}  apply_to_robot={'ON' if self.camera_apply_enabled else 'OFF'}"
        )
        self._set_camera_debug_text(txt)

    def _vec_sub(self, a, b):
        return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

    def _vec_norm(self, v):
        n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        if n < 1e-9:
            return (0.0, 0.0, 0.0), 0.0
        return (v[0] / n, v[1] / n, v[2] / n), n

    def _angle_between(self, a, b):
        na, la = self._vec_norm(a)
        nb, lb = self._vec_norm(b)
        if la < 1e-9 or lb < 1e-9:
            return 0.0
        dot = na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2]
        dot = min(1.0, max(-1.0, dot))
        return math.degrees(math.acos(dot))

    def _angle_between_2d(self, a, b):
        ax, ay = a
        bx, by = b
        la = math.hypot(ax, ay)
        lb = math.hypot(bx, by)
        if la < 1e-9 or lb < 1e-9:
            return 0.0
        dot = (ax * bx + ay * by) / (la * lb)
        dot = min(1.0, max(-1.0, dot))
        return math.degrees(math.acos(dot))

    def _signed_angle_2d(self, a, b):
        ax, ay = a
        bx, by = b
        la = math.hypot(ax, ay)
        lb = math.hypot(bx, by)
        if la < 1e-9 or lb < 1e-9:
            return 0.0
        cross = ax * by - ay * bx
        dot = ax * bx + ay * by
        return math.degrees(math.atan2(cross, dot))

    def _vec_dot(self, a, b):
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

    def _vec_cross(self, a, b):
        return (
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        )

    def _vec_project_plane(self, v, normal):
        nn, ln = self._vec_norm(normal)
        if ln < 1e-9:
            return (0.0, 0.0, 0.0)
        d = self._vec_dot(v, nn)
        return (v[0] - d * nn[0], v[1] - d * nn[1], v[2] - d * nn[2])

    def _best_reference_perp_axis(self, axis):
        # Pick a stable reference vector not parallel to axis.
        candidates = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        best = (1.0, 0.0, 0.0)
        best_len = -1.0
        for c in candidates:
            p = self._vec_project_plane(c, axis)
            _, plen = self._vec_norm(p)
            if plen > best_len:
                best_len = plen
                best = p
        return best

    def _signed_angle_around_axis(self, ref_v, cur_v, axis):
        a_n, a_len = self._vec_norm(axis)
        r = self._vec_project_plane(ref_v, a_n)
        c = self._vec_project_plane(cur_v, a_n)
        r_n, r_len = self._vec_norm(r)
        c_n, c_len = self._vec_norm(c)
        if a_len < 1e-9 or r_len < 1e-9 or c_len < 1e-9:
            return 0.0
        dot = self._vec_dot(r_n, c_n)
        dot = min(1.0, max(-1.0, dot))
        ang = math.degrees(math.acos(dot))
        cross_rc = self._vec_cross(r_n, c_n)
        sign = 1.0 if self._vec_dot(cross_rc, a_n) >= 0.0 else -1.0
        return ang * sign

    def _pitch_from_yz(self, v) -> float:
        # Signed pitch in camera Y-Z plane. Useful for wrist forward/back bend.
        return math.degrees(math.atan2(v[2], -v[1] + 1e-9))

    def _normalize_angle_deg(self, deg: float) -> float:
        while deg > 180.0:
            deg -= 360.0
        while deg < -180.0:
            deg += 360.0
        return deg

    def _fold_to_pm90(self, deg: float) -> float:
        deg = self._normalize_angle_deg(deg)
        if deg > 90.0:
            deg -= 180.0
        elif deg < -90.0:
            deg += 180.0
        return deg

    def _median(self, values):
        if not values:
            return 0.0
        s = sorted(values)
        n = len(s)
        mid = n // 2
        if (n % 2) == 1:
            return float(s[mid])
        return 0.5 * (s[mid - 1] + s[mid])

    def _clamp(self, v: float, lo: float, hi: float) -> float:
        return lo if v < lo else hi if v > hi else v

    def _landmark_xy(self, landmarks, idx: int):
        lm = landmarks[idx]
        return float(lm.x), float(lm.y)

    def _draw_arm_debug_overlay(self, frame, landmarks, angles: dict, mapped: dict,
                                side: str = "R", text_row: int = 0) -> None:
        h, w = frame.shape[:2]

        def to_px(x: float, y: float):
            return int(self._clamp(x, 0.0, 1.0) * (w - 1)), int(self._clamp(y, 0.0, 1.0) * (h - 1))

        i_sh, _hip, i_el, i_wr, i_pk, i_ix, i_th = self.ARM_LANDMARKS[side]
        rs = self._landmark_xy(landmarks, i_sh)
        re = self._landmark_xy(landmarks, i_el)
        rw = self._landmark_xy(landmarks, i_wr)
        rp = self._landmark_xy(landmarks, i_pk)
        ri = self._landmark_xy(landmarks, i_ix)
        rt = self._landmark_xy(landmarks, i_th)
        tip = ri
        robot_arm = "L" if side == self.CAMERA_SIDE_FOR_ROBOT_ARM["L"] else "R"

        p_sh = to_px(rs[0], rs[1])
        p_el = to_px(re[0], re[1])
        p_wr = to_px(rw[0], rw[1])
        p_pk = to_px(rp[0], rp[1])
        p_ix = to_px(ri[0], ri[1])
        p_th = to_px(rt[0], rt[1])
        p_tip = to_px(tip[0], tip[1])

        cv2.line(frame, p_sh, p_el, (0, 255, 255), 2)
        cv2.line(frame, p_el, p_wr, (0, 200, 255), 2)
        cv2.line(frame, p_wr, p_tip, (255, 120, 0), 2)
        cv2.line(frame, p_wr, p_ix, (200, 120, 0), 1)
        cv2.line(frame, p_wr, p_pk, (200, 120, 0), 1)
        cv2.line(frame, p_wr, p_th, (200, 120, 0), 1)
        cv2.circle(frame, p_sh, 6, (0, 255, 0), -1)
        cv2.circle(frame, p_el, 6, (255, 170, 0), -1)
        cv2.circle(frame, p_wr, 6, (255, 80, 80), -1)
        cv2.circle(frame, p_ix, 4, (180, 140, 30), -1)
        cv2.circle(frame, p_pk, 4, (180, 140, 30), -1)
        cv2.circle(frame, p_th, 4, (180, 140, 30), -1)
        cv2.circle(frame, p_tip, 5, (255, 120, 0), -1)

        cv2.putText(frame, f"{robot_arm}-Shoulder", (p_sh[0] + 8, p_sh[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 220, 20), 1)
        cv2.putText(frame, f"{robot_arm}-Elbow", (p_el[0] + 8, p_el[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 180, 0), 1)
        cv2.putText(frame, f"{robot_arm}-Wrist", (p_wr[0] + 8, p_wr[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 80, 80), 1)
        cv2.putText(frame, f"{robot_arm}-Tip", (p_tip[0] + 8, p_tip[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 120, 0), 1)

        y0 = 22 + text_row * 18
        dy = 18
        lines = [
            f"[robot {robot_arm}] swing={angles.get('shoulder_swing', 0.0):+.1f} conf={angles.get('shoulder_swing_conf', 0.0):.2f} sh_x_axial={angles['shoulder_x_axial']:+.1f}",
            f"elbow={angles['elbow_flex']:.1f} wrist={angles['wrist_flex']:.1f} w_axis={angles['wrist_axis_roll']:+.1f}",
            f"map m1={mapped['m1']:+.1f} shx={mapped['sh_x']:+.1f} shy={mapped['sh_y']:+.1f} elx={mapped['el_x']:+.1f} ely={mapped['el_y']:.1f} m6={mapped['m6']:+.1f}",
        ]
        for i, line in enumerate(lines):
            y = y0 + i * dy
            cv2.putText(frame, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (245, 245, 245), 2)
            cv2.putText(frame, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (30, 30, 30), 1)

    # BlazePose landmark indices (stable across solutions/tasks APIs)
    #   (shoulder, hip, elbow, wrist, pinky, index, thumb)
    ARM_LANDMARKS = {
        "R": (12, 24, 14, 16, 18, 20, 22),
        "L": (11, 23, 13, 15, 17, 19, 21),
    }
    # Which tracked body side drives which robot arm.  "R" landmarks have always
    # driven the robot's left arm (mirror view); the "L" landmarks drive the right arm.
    CAMERA_SIDE_FOR_ROBOT_ARM = {"L": "R", "R": "L"}

    class _MirroredLandmark:
        """Body-side mirror (x -> 1 - x) so the left arm uses the exact same math as the right."""
        __slots__ = ("x", "y", "z", "visibility")

        def __init__(self, lm):
            self.x = 1.0 - float(lm.x)
            self.y = float(lm.y)
            self.z = float(lm.z)
            self.visibility = float(getattr(lm, "visibility", 1.0) or 0.0)

    def _arm_landmarks(self, landmarks, side: str):
        pts = [landmarks[i] for i in self.ARM_LANDMARKS[side]]
        if side == "L":
            pts = [self._MirroredLandmark(p) for p in pts]
        return pts

    DEFAULT_UPPER_ARM_RATIO = 0.85

    def _shoulder_swing_from_foreshortening(self, landmarks, side, rs, re, upper):
        aspect = float(self.camera_aspect)
        ls, rsh = landmarks[11], landmarks[12]
        width = math.hypot((float(ls.x) - float(rsh.x)) * aspect, float(ls.y) - float(rsh.y))
        self.camera_swing_last_f[side] = 1.0
        self.camera_arm2d[side] = (180.0, 0.0)
        if width < 1e-6:
            return 0.0, 0.0
        # Raw (un-mirrored) points: "away from the body" = from the other shoulder toward this one
        i_sh, _hip, i_el = self.ARM_LANDMARKS[side][:3]
        i_other = 11 if i_sh == 12 else 12
        sh_raw, el_raw, other_raw = landmarks[i_sh], landmarks[i_el], landmarks[i_other]
        out_sign = 1.0 if float(sh_raw.x) >= float(other_raw.x) else -1.0
        ux = (float(el_raw.x) - float(sh_raw.x)) * aspect * out_sign   # + = away from the body
        uy = float(el_raw.y) - float(sh_raw.y)
        r = math.hypot(ux, uy) / width   # on-screen upper-arm length in shoulder widths
        self.camera_swing_last_r[side] = r
        # 2D direction of the upper arm vs "straight out to the side" (for T-pose detection)
        out_dev = abs(math.degrees(math.atan2(uy, ux))) if r > 1e-6 else 180.0
        self.camera_arm2d[side] = (out_dev, r)
        if self.camera_world_mode:
            # BodyTracker3D world landmarks are metric 3D: read forward/back directly.
            fwd3 = -(float(el_raw.z) - float(sh_raw.z))      # + = toward the camera
            if self._get_map_var("sh_z_allow_back", 0.0) < 0.5:
                fwd3 = max(0.0, fwd3)
            horiz = math.hypot(ux, fwd3)
            length = math.sqrt(ux * ux + uy * uy + fwd3 * fwd3)
            self.camera_swing_last_f[side] = 0.0              # elbow: use the 3D angle
            if length < 1e-6:
                return 0.0, 0.0
            conf = min(1.0, horiz / length)
            swing = math.degrees(math.atan2(fwd3, ux)) if horiz > 1e-6 else 0.0
            return swing, conf
        # Body turned away from the camera -> shoulder width on screen is not trustworthy
        if abs(float(ls.z) - float(rsh.z)) > 0.6 * abs(float(ls.x) - float(rsh.x)):
            return 0.0, 0.0
        ref = self.camera_swing_ref.setdefault(side, {"cal": None, "max": 0.0})
        # Before T-pose calibration use a typical body proportion (upper arm ~0.85 shoulder width).
        # A running maximum was tried first but one frame with the body turned sideways ruins it.
        r_ref = ref["cal"] or self.DEFAULT_UPPER_ARM_RATIO
        f = min(1.0, r / r_ref)
        self.camera_swing_last_f[side] = f
        fwd = math.sqrt(max(0.0, 1.0 - f * f))
        out = ux / (r_ref * width)
        if self._get_map_var("sh_z_allow_back", 0.0) >= 0.5 and upper[2] > 0.0:
            fwd = -fwd                    # behind the body (depth guess, only when allowed)
        conf = min(1.0, math.hypot(out, fwd))
        swing = math.degrees(math.atan2(fwd, out)) if conf > 1e-6 else 0.0
        return swing, conf

    def _calibrate_camera_tpose(self) -> None:
        """Start a 3 s countdown; at zero the camera's current pose becomes the robot T-pose."""
        if not self.camera_running:
            self.camera_status_var.set("T-pose: start the camera first")
            return
        self.camera_tpose_deadline = time.time() + TPOSE_COUNTDOWN_S
        self.camera_tpose_ok_since = None
        self.camera_status_var.set(f"T-pose in {TPOSE_COUNTDOWN_S:.0f} s - stretch both arms out to the sides")

    def _looks_like_tpose(self, angles: dict) -> bool:
        """Arm out to the side, straight and roughly horizontal."""
        if self.camera_world_mode:
            # BodyTracker3D: real 3D directions are available
            return (float(angles.get("shoulder_swing_conf", 0.0)) >= 0.85
                    and abs(float(angles.get("shoulder_swing", 0.0))) <= 25.0
                    and float(angles.get("elbow_flex", 0.0)) >= 150.0
                    and abs(float(angles.get("shoulder_pitch", 0.0)) - 90.0) <= 30.0)
        # Only what the camera sees directly (no depth, no calibration needed):
        # upper arm points sideways within 25 deg, looks long, elbow nearly straight.
        return (float(angles.get("upper_2d_out_dev", 180.0)) <= 25.0
                and float(angles.get("upper_2d_ratio", 0.0)) >= 0.45
                and float(angles.get("elbow_flex", 0.0)) >= 150.0)

    def _capture_tpose(self, captures: dict) -> str:
        """captures: robot arm -> (side, smoothed angles, mapped values before offsets).
        Runs in the camera thread at the end of the countdown."""
        got = []
        pitches = []
        for arm, (side, angles, raw_m) in captures.items():
            r = self.camera_swing_last_r.get(side)
            if r and r > 1e-6:      # real upper-arm length for the forward/back swing
                self.camera_swing_ref.setdefault(side, {"cal": None, "max": 0.0})["cal"] = r
            pitches.append(float(angles["shoulder_pitch"]))
            self.camera_zero_offsets[arm] = {
                key: tval - float(raw_m[key]) for key, (tval, _lo, _hi) in TPOSE_ZERO_KEYS.items()
            }
            self.camera_m1_state[arm] = {"value": 0.0, "t": None}
            got.append(arm)
        if pitches:                 # this body angle now means Shoulder Y = 0
            zero_pitch = sum(pitches) / len(pitches)
            self.root.after(0, lambda v=round(zero_pitch, 1): self.camera_map_vars["sh_y_in_zero"].set(v))
        self.root.after(0, lambda arms=tuple(got): self._set_arms_to_tpose(arms))
        return "T-pose set: " + (", ".join(got) if got else "no arm seen")

    def _set_arms_to_tpose(self, arms) -> None:
        for arm in arms:
            prefix = "" if arm == "L" else "r_"
            for key, val in ARM_TPOSE.items():
                self.slider_vars[prefix + key].set(val)
        self._control_dirty = True

    def _compute_right_arm_angles(self, landmarks, side: str = "R"):
        # side="L" computes the person's other arm, mirrored so the angle signs match side "R".
        rs, rh, re, rw, rp, ri, rt = self._arm_landmarks(landmarks, side)

        shoulder = (rs.x, rs.y, rs.z)
        hip = (rh.x, rh.y, rh.z)
        elbow = (re.x, re.y, re.z)
        wrist = (rw.x, rw.y, rw.z)
        hand_tip = (ri.x, ri.y, ri.z)
        hand_side = (ri.x - rp.x, ri.y - rp.y, ri.z - rp.z)
        hand_index_vec = (ri.x - rw.x, ri.y - rw.y, ri.z - rw.z)
        hand_pinky_vec = (rp.x - rw.x, rp.y - rw.y, rp.z - rw.z)

        torso = self._vec_sub(hip, shoulder)
        upper = self._vec_sub(elbow, shoulder)
        fore = self._vec_sub(wrist, elbow)
        hand_tip_vec = self._vec_sub(hand_tip, wrist)

        # 2D elbow angle (image plane) to match yellow/orange overlay segment angle exactly.
        upper_2d_from_elbow = (rs.x - re.x, rs.y - re.y)
        fore_2d_from_elbow = (rw.x - re.x, rw.y - re.y)
        elbow_flex_2d = self._angle_between_2d(upper_2d_from_elbow, fore_2d_from_elbow)

        shoulder_yaw = math.degrees(math.atan2(upper[0], -upper[1] + 1e-9))
        # Shoulder Y is defined as the angle between torso and upper arm.
        shoulder_pitch = self._angle_between(torso, upper)
        # Shoulder Z is defined as upper-arm rotation around torso axis.
        torso_ref = self._best_reference_perp_axis(torso)
        shoulder_z_axial = self._signed_angle_around_axis(torso_ref, upper, torso)
        shoulder_z_axial = self._clamp(self._normalize_angle_deg(shoulder_z_axial), -90.0, 90.0)
        # Shoulder swing (M1/M7): forward/back direction of the upper arm seen from above.
        # Uses only what the camera really sees: an arm pointing at the camera looks short.
        #   f   = on-screen upper-arm length / its real length (from T-pose calibration)
        #   fwd = sqrt(1 - f^2)   (how much of the arm points toward the camera)
        #   out = sideways part (on screen, away from the body)
        # MediaPipe depth (z) is used only for the sign, and only if "Sh Z Allow Back" = 1.
        shoulder_swing, shoulder_swing_conf = self._shoulder_swing_from_foreshortening(
            landmarks, side, rs, re, upper)
        # Shoulder X: lower-arm rotation around upper-arm axis.
        # Use a stable reference perpendicular to the upper-arm axis to avoid
        # degeneracy when torso and upper-arm become nearly parallel.
        shoulder_x_ref = self._best_reference_perp_axis(upper)
        shoulder_x_axial = self._signed_angle_around_axis(shoulder_x_ref, fore, upper)
        shoulder_x_axial = self._clamp(self._normalize_angle_deg(shoulder_x_axial), -90.0, 90.0)
        elbow_flex = elbow_flex_2d
        # Elbow: the 2D angle is exact while the arm is in the image plane, but meaningless when
        # the arm points at the camera (e.g. arms straight forward).  Blend toward the 3D angle
        # as the upper arm gets shorter on screen.
        f_vis = float(self.camera_swing_last_f.get(side, 1.0))
        w2d = min(1.0, max(0.0, (f_vis - 0.3) / 0.5))
        elbow_flex_3d = self._angle_between(self._vec_sub(shoulder, elbow), fore)
        elbow_flex = w2d * elbow_flex + (1.0 - w2d) * elbow_flex_3d
        # 2D wrist angle (image plane) to match overlay segments exactly.
        # Use distal forearm direction (Elbow->Wrist), so straight pose is near 0 deg
        # instead of flipping around +/-180.
        # Hand-arm bend as seen by the camera: forearm (elbow -> wrist) vs hand
        # (wrist -> midpoint of index and pinky knuckles), signed, in the image plane.
        # Straight hand = 0. x is scaled by the image aspect so angles are true on screen.
        asp = 1.0 if self.camera_world_mode else float(self.camera_aspect)
        hx = (ri.x + rp.x) * 0.5 - rw.x
        hy = (ri.y + rp.y) * 0.5 - rw.y
        fore_2d_from_wrist = ((rw.x - re.x) * asp, rw.y - re.y)
        tip_2d_from_wrist = (hx * asp, hy)
        wrist_flex = self._signed_angle_2d(fore_2d_from_wrist, tip_2d_from_wrist)

        # Wrist rotation around lower-arm axis (pronation/supination proxy).
        # Use camera-fixed reference projected to forearm normal plane so this is
        # absolute (no start-time zeroing) while still rotating about the orange axis.
        camera_up = (0.0, -1.0, 0.0)
        camera_right = (1.0, 0.0, 0.0)
        wrist_axis_ref = self._vec_project_plane(camera_up, fore)
        _, wrist_axis_ref_len = self._vec_norm(wrist_axis_ref)
        if wrist_axis_ref_len < 1e-6:
            wrist_axis_ref = self._vec_project_plane(camera_right, fore)
            _, wrist_axis_ref_len = self._vec_norm(wrist_axis_ref)
            if wrist_axis_ref_len < 1e-6:
                wrist_axis_ref = self._best_reference_perp_axis(fore)
        # Use palm normal (index x pinky) for pronation/supination; this tracks
        # palm up/down more reliably than side vector alone.
        hand_normal = self._vec_cross(hand_index_vec, hand_pinky_vec)
        hand_norm_proj = self._vec_project_plane(hand_normal, fore)
        hand_side_proj = self._vec_project_plane(hand_side, fore)
        _, hand_norm_len = self._vec_norm(hand_norm_proj)
        _, hand_side_len = self._vec_norm(hand_side_proj)

        # Pick the in-plane hand vector with stronger geometric support.
        if hand_norm_len >= hand_side_len and hand_norm_len > 1e-6:
            hand_rot_vec = hand_norm_proj
        elif hand_side_len > 1e-6:
            hand_rot_vec = hand_side_proj
        else:
            hand_rot_vec = hand_side

        wrist_axis_roll = self._signed_angle_around_axis(wrist_axis_ref, hand_rot_vec, fore)
        wrist_axis_roll = self._normalize_angle_deg(wrist_axis_roll)

        forearm_roll = math.degrees(math.atan2(fore[1], fore[0] + 1e-9))

        # Wrist side-to-side tilt (radial/ulnar deviation) for M6/M12:
        # in the palm plane (forearm direction e1, thumb-side direction e2) the angle of the
        # hand direction (wrist -> between index and pinky knuckles). + = toward the thumb side.
        wrist_dev = 0.0
        e1, e1_len = self._vec_norm(fore)
        if e1_len > 1e-6:
            hand_dir = ((ri.x + rp.x) * 0.5 - rw.x, (ri.y + rp.y) * 0.5 - rw.y, (ri.z + rp.z) * 0.5 - rw.z)
            a = hand_side
            a_along = sum(a[i] * e1[i] for i in range(3))
            e2_raw = tuple(a[i] - a_along * e1[i] for i in range(3))
            e2, e2_len = self._vec_norm(e2_raw)
            if e2_len > 1e-6:
                x = sum(hand_dir[i] * e1[i] for i in range(3))
                y = sum(hand_dir[i] * e2[i] for i in range(3))
                if abs(x) + abs(y) > 1e-6:
                    wrist_dev = self._clamp(math.degrees(math.atan2(y, x)), -60.0, 60.0)

        return {
            "shoulder_yaw": shoulder_yaw,
            "shoulder_pitch": shoulder_pitch,
            "shoulder_z_axial": shoulder_z_axial,
            "shoulder_swing": shoulder_swing,
            "shoulder_swing_conf": shoulder_swing_conf,
            "upper_2d_out_dev": self.camera_arm2d.get(side, (180.0, 0.0))[0],
            "upper_2d_ratio": self.camera_arm2d.get(side, (180.0, 0.0))[1],
            "shoulder_x_axial": shoulder_x_axial,
            "elbow_flex": elbow_flex,
            "wrist_flex": wrist_flex,
            "wrist_dev": wrist_dev,
            # how sure the tracker is about the hand points (wrist, index, pinky); 0..1
            "hand_vis": min(float(getattr(p, "visibility", 1.0) or 0.0) for p in (rw, ri, rp)),
            "wrist_axis_roll": wrist_axis_roll,
            "forearm_roll": forearm_roll,
        }

    def _smooth_camera_angles(self, angles: dict, side: str = "R") -> dict:
        # Wrist landmarks are noisier than shoulder/elbow; median prefilter helps suppress spikes.
        wrist_raw = float(angles.get("wrist_flex", 0.0))
        history = self.camera_wrist_history[side]
        history.append(wrist_raw)
        angles = dict(angles)
        angles["wrist_flex"] = self._median(history)
        dev_hist = self.camera_wrist_dev_history.setdefault(side, deque(maxlen=5))
        dev_hist.append(float(angles.get("wrist_dev", 0.0)))
        angles["wrist_dev"] = self._median(dev_hist)

        filtered = self.camera_filtered_angles.get(side)
        if filtered is None:
            self.camera_filtered_angles[side] = dict(angles)
            return dict(angles)

        def smooth_signed(prev: float, cur: float, alpha: float) -> float:
            d = self._normalize_angle_deg(cur - prev)
            return self._normalize_angle_deg(prev + d * (1.0 - alpha))

        def smooth_signed_adaptive(prev: float, cur: float, alpha_base: float, fast_threshold: float) -> float:
            d = self._normalize_angle_deg(cur - prev)
            ad = abs(d)
            if ad >= fast_threshold:
                # Big motion: respond quickly.
                alpha = max(0.20, alpha_base - 0.45)
            elif ad <= 0.8:
                # Tiny motion: heavily damp jitter.
                alpha = min(0.985, alpha_base + 0.08)
            else:
                # Blend between jitter damping and responsiveness.
                t = (ad - 0.8) / max(1e-6, (fast_threshold - 0.8))
                slow_alpha = min(0.985, alpha_base + 0.08)
                fast_alpha = max(0.20, alpha_base - 0.45)
                alpha = slow_alpha * (1.0 - t) + fast_alpha * t
            return self._normalize_angle_deg(prev + d * (1.0 - alpha))

        a = self.camera_smoothing
        out = {}
        for key, val in angles.items():
            prev = filtered.get(key, val)
            if key in ("wrist_flex", "wrist_dev"):
                # Adaptive wrist smoothing: stable at rest, responsive in motion.
                wrist_alpha_base = min(0.95, max(0.55, a))
                out[key] = smooth_signed_adaptive(prev, float(val), wrist_alpha_base, fast_threshold=10.0)
            elif key in ("shoulder_yaw", "shoulder_z_axial", "shoulder_x_axial", "wrist_axis_roll", "forearm_roll",
                         "shoulder_swing"):
                out[key] = smooth_signed(prev, float(val), a)
            else:
                out[key] = prev * a + float(val) * (1.0 - a)
        self.camera_filtered_angles[side] = dict(out)
        return out

    # Below this confidence (upper arm within ~35 deg of vertical) the swing is not trusted
    SHOULDER_SWING_MIN_CONF = 0.55
    # Below this landmark visibility the hand points are ignored and the wrist holds its position
    HAND_MIN_VIS = 0.5

    def _stabilize_m1(self, arm: str, target: float, conf: float) -> float:
        """M1/M7 from the camera: hold while the arm is near vertical, then rate-limit.
        Called once per camera frame per robot arm."""
        state = self.camera_m1_state.setdefault(arm, {"value": None, "t": None})
        now = time.time()
        prev = state["value"]
        if prev is None:
            prefix = "" if arm == "L" else "r_"
            try:
                prev = float(self.slider_vars[prefix + "m1_pos_deg"].get())
            except Exception:
                prev = 0.0
        if conf < self.SHOULDER_SWING_MIN_CONF:
            # A: arm near vertical (attention / hands up): forward-back is undefined.
            # Go back to 0 (arm-out reference) at the rate limit, so "arms at sides" (attention pose) always ends at 0.
            target = 0.0
        rate = abs(self._get_map_var("sh_z_rate", 60.0))
        dt = 0.05 if state["t"] is None else min(0.2, max(0.0, now - state["t"]))
        step = rate * dt                        # C: never faster than rate deg/s
        value = prev + max(-step, min(step, target - prev))
        state["value"], state["t"] = value, now
        return value

    def _rate_limit(self, arm: str, key: str, target: float, rate: float) -> float:
        """Move a camera-driven joint toward target no faster than rate deg/s."""
        now = time.time()
        prev, t = self.camera_rate_state.get((arm, key), (None, None))
        if prev is None:
            self.camera_rate_state[(arm, key)] = (target, now)
            return target
        dt = min(0.2, max(0.0, now - t))
        step = rate * dt
        value = prev + max(-step, min(step, target - prev))
        self.camera_rate_state[(arm, key)] = (value, now)
        return value

    def _apply_camera_angles(self, mapped_by_arm: dict) -> None:
        """mapped_by_arm: {"L": mapped values for robot left arm, "R": ... right arm}"""
        if self.timeline_playing:
            return

        for arm, mapped in mapped_by_arm.items():
            if mapped is None:
                continue
            prefix = "" if arm == "L" else "r_"
            follow = {k: bool(v.get()) for k, v in self.camera_follow.items()}
            if follow["shoulder"]:
                self.slider_vars[prefix + "m1_pos_deg"].set(mapped["m1"])
                self.slider_vars[prefix + "sh_x_deg"].set(mapped["sh_x"])
                self.slider_vars[prefix + "sh_y_deg"].set(mapped["sh_y"])
            if follow["elbow"]:
                self.slider_vars[prefix + "el_x_deg"].set(mapped["el_x"])
                self.slider_vars[prefix + "el_y_deg"].set(mapped["el_y"])
            if follow["wrist"] and mapped.get("hand_ok", True):
                self.slider_vars[prefix + "m6_pos_deg"].set(mapped["m6"])
        self._control_dirty = True

    def _process_pose_frame(self, landmarks, frame, last_no_pose_ui_update: float) -> float:
        """One pose frame (from the webcam or BodyTracker3D): angles -> mapping -> sliders,
        overlay text and the T-pose calibration.  Returns the updated no-pose UI timestamp."""
        captures = {}
        if landmarks is not None:
            # Track the robot arms selected in "Camera target" (L, R or LR)
            target = self.camera_target_var.get()
            robot_arms = [arm for arm in ("L", "R") if arm in target] or ["L"]
            angles_by_arm = {}
            raw_angles = angles = mapped = None
            tpose_due = (self.camera_tpose_deadline is not None
                         and time.time() >= self.camera_tpose_deadline)
            for arm in robot_arms:
                side = self.CAMERA_SIDE_FOR_ROBOT_ARM[arm]
                raw = self._compute_right_arm_angles(landmarks, side)
                smoothed = self._smooth_camera_angles(raw, side)
                m = self._map_camera_angles(smoothed)
                if tpose_due:
                    captures[arm] = (side, dict(smoothed), dict(m))
                # T-pose zero offsets (twists, wrist, elbow straight)
                for key, off in self.camera_zero_offsets.get(arm, {}).items():
                    _t, lo, hi = TPOSE_ZERO_KEYS[key]
                    m[key] = self._clamp(m[key] + off, lo, hi)
                m["m1"] = self._stabilize_m1(arm, m["m1"], float(smoothed.get("shoulder_swing_conf", 0.0)))
                # Hand points not trusted (hand hidden, blurred, out of frame): hold the wrist where it is.
                m["hand_ok"] = float(smoothed.get("hand_vis", 1.0)) >= self.HAND_MIN_VIS
                if not m["hand_ok"]:
                    held = self.camera_rate_state.get((arm, "m6"), (None, None))[0]
                    m["m6"] = held if held is not None else 0.0
                for key, rate in CAMERA_MAX_RATE.items():
                    m[key] = self._rate_limit(arm, key, m[key], rate)
                angles_by_arm[arm] = m
                if self.camera_overlay_enabled and not self.camera_world_mode:
                    self._draw_arm_debug_overlay(frame, landmarks, smoothed, m, side=side,
                                                 text_row=0 if arm == robot_arms[0] else 3)
                elif self.camera_overlay_enabled:
                    row = 0 if arm == robot_arms[0] else 1
                    txt = (f"[robot {arm}] m1={m['m1']:+.0f} shx={m['sh_x']:+.0f} shy={m['sh_y']:+.0f} "
                           f"elx={m['el_x']:+.0f} ely={m['el_y']:.0f} m6={m['m6']:+.0f}{'' if m['hand_ok'] else '(hand?)'} "
                           f"swing={smoothed.get('shoulder_swing', 0.0):+.0f}")
                    cv2.putText(frame, txt, (8, 20 + row * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 2)
                    cv2.putText(frame, txt, (8, 20 + row * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1)
                if raw_angles is None:   # status/debug text shows the first tracked arm
                    raw_angles, angles, mapped = raw, smoothed, m

            info = (
                f"Camera: yaw={angles['shoulder_yaw']:+.1f} pitch={angles['shoulder_pitch']:+.1f} "
                f"elbow={angles['elbow_flex']:.1f} wrist={angles['wrist_flex']:.1f} roll={angles['forearm_roll']:+.1f}"
            )
            self.root.after(0, lambda s=info: self.camera_status_var.set(s))
            self.root.after(
                0,
                lambda r=dict(raw_angles), s=dict(angles), m=dict(mapped): self._update_camera_debug_ui(r, s, m),
            )

            if self.camera_apply_enabled:
                self.root.after(0, lambda a=dict(angles_by_arm): self._apply_camera_angles(a))  # mapped values
        else:
            now_t = time.time()
            if (now_t - last_no_pose_ui_update) >= 0.25:
                last_no_pose_ui_update = now_t
                self.root.after(0, lambda: self._set_camera_debug_text("No pose landmarks detected"))

        # T-pose countdown, then wait until a real T-pose is held, then capture
        if self.camera_tpose_deadline is not None:
            now_t = time.time()
            remain = self.camera_tpose_deadline - now_t
            msg = None
            label = None
            if remain > 0.0:
                label = f"T-POSE {remain:0.1f}"
            elif remain < -TPOSE_TIMEOUT_S:
                msg = "T-pose: no T-pose seen - not calibrated, press again"
            else:
                is_t = bool(captures) and all(self._looks_like_tpose(c[1]) for c in captures.values())
                if not is_t:
                    self.camera_tpose_ok_since = None
                    label = "HOLD T-POSE"
                else:
                    if self.camera_tpose_ok_since is None:
                        self.camera_tpose_ok_since = now_t
                    held = now_t - self.camera_tpose_ok_since
                    label = f"HOLD T-POSE {held:0.1f}"
                    if held >= TPOSE_HOLD_S:
                        msg = self._capture_tpose(captures)
                        label = None
            if msg is not None:
                self.camera_tpose_deadline = None
                self.camera_tpose_ok_since = None
                self.root.after(0, lambda s=msg: self.camera_status_var.set(s))
            if label:
                cv2.putText(frame, label, (20, frame.shape[0] - 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 255), 4)
        return last_no_pose_ui_update

    class _WorldLM:
        """BodyTracker3D landmark [x, y_up, z_toward_camera, visibility] in MediaPipe's
        convention (y down, z smaller toward the camera), metres, hip-centred."""
        __slots__ = ("x", "y", "z", "visibility")

        def __init__(self, v):
            self.x = float(v[0])
            self.y = -float(v[1])
            self.z = -float(v[2])
            self.visibility = float(v[3]) if len(v) > 3 else 1.0

    BT3D_PREVIEW_WIDTH = 960
    BT3D_PREVIEW_QUALITY = 85
    BT3D_START_TIMEOUT_S = 90.0     # first start loads torch + YOLO + MediaPipe

    def _start_bt3d_server(self) -> str:
        """Start BodyTracker3D's server.py in the background (no browser, no extra window)."""
        if self.bt3d_proc is not None and self.bt3d_proc.poll() is None:
            return "already running"
        root_dir = self.bt3d_dir
        server = os.path.join(root_dir, "server.py")
        if not os.path.exists(server):
            raise RuntimeError(f"BodyTracker3D not found: {server}")
        py = os.path.join(root_dir, ".venv", "Scripts", "python.exe")
        if not os.path.exists(py):
            py = os.path.join(root_dir, ".venv", "bin", "python")
        if not os.path.exists(py):
            raise RuntimeError(f"BodyTracker3D venv missing ({py}) - run its setup.bat once")
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        log = open(os.path.join(root_dir, "server_from_gf3.log"), "w", encoding="utf-8")
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self.bt3d_proc = subprocess.Popen(
            [py, server, "--no-browser",
             "--preview-width", str(self.BT3D_PREVIEW_WIDTH),
             "--preview-quality", str(self.BT3D_PREVIEW_QUALITY)],
            cwd=root_dir, env=env, stdout=log, stderr=subprocess.STDOUT, creationflags=flags)
        return "started"

    def _stop_bt3d_server(self) -> None:
        proc = self.bt3d_proc
        self.bt3d_proc = None
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def _bt3d_loop(self) -> None:
        """Pose source: BodyTracker3D (run.bat) over WebSocket."""
        final_status = "Camera: stopped"
        preview_enabled = True
        try:
            try:
                from websockets.sync.client import connect
            except Exception as exc:
                final_status = f"BodyTracker3D: pip install websockets  ({exc})"
                return
            url = self.bt3d_url_var.get().strip() or "ws://127.0.0.1:8765"
            self.camera_world_mode = True
            self.camera_aspect = 1.0
            self.root.after(0, lambda: self.camera_status_var.set(f"BodyTracker3D: connecting {url}"))
            ws_conn = None
            started_at = None
            while self.camera_running and ws_conn is None:
                try:
                    ws_conn = connect(url, max_size=None, open_timeout=2)
                except Exception:
                    if started_at is None:
                        # Not running yet -> start it ourselves (one program to launch)
                        self._start_bt3d_server()
                        started_at = time.time()
                    elif self.bt3d_proc is not None and self.bt3d_proc.poll() is not None:
                        raise RuntimeError("BodyTracker3D server exited - see server_from_gf3.log")
                    elif time.time() - started_at > self.BT3D_START_TIMEOUT_S:
                        raise RuntimeError("BodyTracker3D server did not start in time")
                    waited = int(time.time() - started_at)
                    self.root.after(0, lambda w=waited: self.camera_status_var.set(
                        f"BodyTracker3D: starting server... {w}s (first start can take ~30 s)"))
                    time.sleep(1.0)
            if ws_conn is None:
                return
            with ws_conn as ws:
                self.root.after(0, lambda: self.camera_status_var.set("BodyTracker3D: running (press q to close view)"))
                last_no_pose_ui_update = 0.0
                while self.camera_running:
                    try:
                        msg = ws.recv(timeout=1.0)
                    except TimeoutError:
                        continue
                    data = json.loads(msg)
                    frame = None
                    if data.get("frame"):
                        buf = np.frombuffer(base64.b64decode(data["frame"]), np.uint8)
                        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
                        if frame is not None:
                            fh, fw = frame.shape[:2]
                            if fw < 640:   # older server sends 320 px: enlarge for viewing
                                frame = cv2.resize(frame, (640, int(640 * fh / max(fw, 1))))
                    if frame is None:
                        frame = np.zeros((360, 640, 3), np.uint8)
                    people = data.get("people") or []
                    landmarks = [self._WorldLM(v) for v in people[0]["lm"]] if people else None
                    last_no_pose_ui_update = self._process_pose_frame(landmarks, frame, last_no_pose_ui_update)
                    self._record_camera_frame(frame)
                    if preview_enabled:
                        try:
                            cv2.imshow("GF3 Camera Arm Tracker", frame)
                            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                                self.camera_running = False
                                break
                        except Exception:
                            preview_enabled = False
        except Exception as exc:
            final_status = f"BodyTracker3D error: {exc}  (is BodyTracker3D run.bat running?)"
        finally:
            self.camera_world_mode = False
            try:
                cv2.destroyWindow("GF3 Camera Arm Tracker")
            except Exception:
                pass
            self.camera_running = False
            self.root.after(0, lambda s=final_status: self.camera_status_var.set(s))

    def _camera_loop(self) -> None:
        cap = None
        pose = None
        pose_landmarker = None
        use_tasks_pose = False
        preview_enabled = True
        final_status = "Camera: stopped"
        try:
            # Probe common camera indices so USB webcams are picked up reliably.
            for camera_index in (0, 1, 2):
                candidate = cv2.VideoCapture(camera_index)
                if candidate.isOpened():
                    cap = candidate
                    break
                candidate.release()

            if cap is None:
                final_status = "Camera: open failed"
                return

            self.root.after(0, lambda: self.camera_status_var.set("Camera: running (press q to close view)"))

            if hasattr(mp, "solutions"):
                pose = mp.solutions.pose.Pose(
                    min_detection_confidence=0.5,
                    min_tracking_confidence=0.5,
                    model_complexity=1,
                )
            else:
                use_tasks_pose = True
                from mediapipe.tasks import python as mp_tasks_python
                from mediapipe.tasks.python import vision as mp_vision

                model_dir = os.path.join(os.path.dirname(__file__), "models")
                os.makedirs(model_dir, exist_ok=True)
                model_path = os.path.join(model_dir, "pose_landmarker_lite.task")
                if not os.path.exists(model_path):
                    self.root.after(
                        0,
                        lambda: self.camera_status_var.set("Camera: downloading pose model..."),
                    )
                    urllib.request.urlretrieve(
                        "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task",
                        model_path,
                    )

                options = mp_vision.PoseLandmarkerOptions(
                    base_options=mp_tasks_python.BaseOptions(model_asset_path=model_path),
                    running_mode=mp_vision.RunningMode.IMAGE,
                    num_poses=1,
                    min_pose_detection_confidence=0.5,
                    min_pose_presence_confidence=0.5,
                    min_tracking_confidence=0.5,
                )
                pose_landmarker = mp_vision.PoseLandmarker.create_from_options(options)

            last_no_pose_ui_update = 0.0
            while self.camera_running:
                ok, frame = cap.read()
                if not ok:
                    continue
                fh, fw = frame.shape[:2]
                if fh > 0:
                    self.camera_aspect = fw / float(fh)

                if self.camera_mirror_enabled:
                    frame = cv2.flip(frame, 1)

                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                landmarks = None

                if use_tasks_pose:
                    mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                    result = pose_landmarker.detect(mp_image)
                    if result.pose_landmarks:
                        landmarks = result.pose_landmarks[0]
                else:
                    result = pose.process(rgb)
                    if result.pose_landmarks is not None:
                        landmarks = result.pose_landmarks.landmark

                last_no_pose_ui_update = self._process_pose_frame(landmarks, frame, last_no_pose_ui_update)
                self._record_camera_frame(frame)

                if preview_enabled:
                    try:
                        cv2.imshow("GF3 Camera Arm Tracker", frame)
                        key = cv2.waitKey(1) & 0xFF
                        if key == ord("q"):
                            self.camera_running = False
                            break
                    except Exception as exc:
                        preview_enabled = False
                        self.root.after(
                            0,
                            lambda e=str(exc): self.camera_status_var.set(
                                f"Camera: running (preview disabled: {e})"
                            ),
                        )
        except Exception as exc:
            final_status = f"Camera error: {exc}"
        finally:
            if pose is not None:
                try:
                    pose.close()
                except Exception:
                    pass
            if pose_landmarker is not None:
                try:
                    pose_landmarker.close()
                except Exception:
                    pass
            if cap is not None:
                cap.release()
            try:
                cv2.destroyWindow("GF3 Camera Arm Tracker")
            except Exception:
                pass
            self.camera_running = False
            self.root.after(0, lambda s=final_status: self.camera_status_var.set(s))

    def _usb_stop(self) -> None:
        self._send_line("USBSTOP")

    def _engage_mask_from_ui(self) -> int:
        # bit0-5 = left M1-M6, bit6-11 = right M7-M12
        mask = 0
        for _tag, _title, prefix, offset in ARM_DEFS:
            for bit, key in enumerate(ARM_AXIS_KEYS):
                if self.axis_engage_vars[prefix + key].get():
                    mask |= 1 << (offset + bit)
        return mask

    def _send_engage_mask(self) -> None:
        mask = self._engage_mask_from_ui()
        self._send_line(f"USBENGAGE {mask}")

    def _on_master_engage_changed(self) -> None:
        if self._updating_engage_ui:
            return
        self._updating_engage_ui = True
        all_on = self.master_engage_var.get()
        for var in self.axis_engage_vars.values():
            var.set(all_on)
        for var in self.arm_engage_vars.values():
            var.set(all_on)
        self._updating_engage_ui = False
        self._send_engage_mask()
        self._control_dirty = True

    def _on_axis_engage_changed(self) -> None:
        if self._updating_engage_ui:
            return
        self._sync_engage_summary_vars()
        self._send_engage_mask()
        self._control_dirty = True

    def _sync_engage_summary_vars(self) -> None:
        # Keep the per-arm and master checkboxes consistent with the axis checkboxes.
        self._updating_engage_ui = True
        for prefix in ARM_PREFIXES:
            self.arm_engage_vars[prefix].set(
                all(self.axis_engage_vars[prefix + key].get() for key in ARM_AXIS_KEYS)
            )
        self.master_engage_var.set(all(var.get() for var in self.axis_engage_vars.values()))
        self._updating_engage_ui = False

    def _on_arm_engage_changed(self, prefix: str) -> None:
        if self._updating_engage_ui:
            return
        on = self.arm_engage_vars[prefix].get()
        self._updating_engage_ui = True
        for key in ARM_AXIS_KEYS:
            self.axis_engage_vars[prefix + key].set(on)
        self._updating_engage_ui = False
        self._sync_engage_summary_vars()
        self._send_engage_mask()
        self._control_dirty = True

    def _control_tick(self) -> None:
        now = time.time()
        try:
            self._update_timeline_playback()

            send_periodic_due = (now - self.last_send) >= 0.05
            if self.serial_port and self.control_enabled.get() and (self._control_dirty or send_periodic_due):
                # Keep controller active even if firmware side drops out intermittently.
                if (now - self.last_enable_refresh) >= 1.0 or int(self.latest.get("active", 1)) == 0:
                    if self._send_line("USBENABLE"):
                        self.last_enable_refresh = now

                # One line, 20 values: left arm 10 + right arm 10
                cmd = "USBCTRL " + " ".join(self._arm_ctrl_fields(prefix) for prefix in ARM_PREFIXES)
                if self._send_line(cmd):
                    self.last_send = now
                    self._control_dirty = False
        finally:
            self.root.after(30, self._control_tick)

    def _arm_ctrl_fields(self, prefix: str) -> str:
        def v(key):
            val = float(self.slider_vars[prefix + key].get())
            lim = SAFE_LIMITS.get(key)
            return max(lim[0], min(lim[1], val)) if lim else val
        return (
            f"{v('m1_pos_deg') / 360.0:.5f} {v('m1_vel'):.3f} "
            f"{v('sh_x_deg') / 360.0:.5f} {v('sh_y_deg') / 360.0:.5f} {v('sh_vel'):.3f} "
            f"{v('el_x_deg') / 360.0:.5f} {v('el_y_deg') / 360.0:.5f} {v('el_vel'):.3f} "
            f"{v('m6_pos_deg') / 360.0:.5f} {v('m6_vel'):.3f}"
        )

    def _reader_loop(self) -> None:
        while self.reader_running and self.serial_port:
            try:
                line = self.serial_port.readline().decode("utf-8", errors="replace").strip()
            except Exception as exc:
                self._handle_connection_lost(f"connection_lost reader_loop_exception={exc}")
                break

            if not line:
                continue

            if line.startswith("USBSTAT"):
                self._handle_usbstat_line(line)
            else:
                self.rx_other_count += 1
                self.last_rx_other_line = line
                self._log_event("RX_OTHER", line)

    def _handle_usbstat_line(self, line: str) -> None:
        tokens = line.split()
        parsed = {}
        for token in tokens[1:]:
            if "=" not in token:
                continue
            k, v = token.split("=", 1)
            try:
                parsed[k] = float(v)
            except ValueError:
                continue

        if not parsed:
            return

        self.latest = parsed
        self.last_stat_rx = time.time()
        self.rx_stat_count += 1
        self._rx_stat_log_counter += 1
        t = parsed.get("ms", 0.0) / 1000.0
        self.time_history.append(t)

        if self._rx_stat_log_counter % 10 == 0:
            self._log_event(
                "RX_STAT",
                (
                    f"active={int(parsed.get('active', 0))} "
                    f"engage={int(parsed.get('engage_mask', 0))} "
                    f"m2_pos={parsed.get('m2_pos', 0.0):+.4f} "
                    f"m3_pos={parsed.get('m3_pos', 0.0):+.4f} "
                    f"m2_vel={parsed.get('m2_vel', 0.0):+.4f} "
                    f"m3_vel={parsed.get('m3_vel', 0.0):+.4f} "
                    f"m2_fault={int(parsed.get('m2_fault', 0))} "
                    f"m3_fault={int(parsed.get('m3_fault', 0))} "
                    f"bus1={int(parsed.get('bus1', -1))} bus2={int(parsed.get('bus2', -1))} "
                    f"m8_pos={parsed.get('m8_pos', 0.0):+.4f} "
                    f"m9_pos={parsed.get('m9_pos', 0.0):+.4f} "
                    f"m8_fault={int(parsed.get('m8_fault', 0))} "
                    f"m9_fault={int(parsed.get('m9_fault', 0))}"
                ),
            )

        for m in range(1, NUM_MOTORS + 1):
            self.data_history[m]["pos"].append(parsed.get(f"m{m}_pos", 0.0))
            self.data_history[m]["temp"].append(parsed.get(f"m{m}_temp", 0.0))
            self.data_history[m]["fet_temp"].append(parsed.get(f"m{m}_fet_temp", 0.0))
            self.data_history[m]["vel"].append(parsed.get(f"m{m}_vel", 0.0))
            self.data_history[m]["torque"].append(parsed.get(f"m{m}_torque", 0.0))

    def _debug_tick(self) -> None:
        if not self.debug_console_enabled:
            self.root.after(1000, self._debug_tick)
            return

        now = time.time()
        active = int(self.latest.get("active", 0))
        engage_mask = int(self.latest.get("engage_mask", 0))
        rx_age_ms = int((now - self.last_stat_rx) * 1000) if self.last_stat_rx > 0 else -1
        tx_age_ms = int((now - self.last_send) * 1000) if self.last_send > 0 else -1
        tx_err = self.last_tx_error if (now - self.last_tx_error_time) < 3.0 else ""

        print(
            (
                f"[GUI DBG] active={active} engage={engage_mask} "
                f"tx_ctrl/s={self.tx_ctrl_count} tx_other/s={self.tx_other_count} "
                f"rx_stat/s={self.rx_stat_count} rx_other/s={self.rx_other_count} "
                f"dirty={int(self._control_dirty)} rx_age={rx_age_ms}ms tx_age={tx_age_ms}ms"
            ),
            flush=True,
        )
        if tx_err:
            print(f"[GUI DBG] tx_error={tx_err}", flush=True)
        if self.last_rx_other_line:
            print(f"[GUI DBG] last_rx_other={self.last_rx_other_line}", flush=True)

        self.tx_ctrl_count = 0
        self.tx_other_count = 0
        self.rx_stat_count = 0
        self.rx_other_count = 0
        self.root.after(1000, self._debug_tick)

    def _status_tick(self) -> None:
        now = time.time()
        try:
            if self.serial_port is None:
                self.status_var.set("Disconnected")
                return

            if self.last_tx_error and (now - self.last_tx_error_time) < 2.0:
                self.status_var.set(f"TX error: {self.last_tx_error}")
                return

            active = int(self.latest.get("active", 0))
            engage_mask = int(self.latest.get("engage_mask", 0))
            fault_count = sum(1 for m in range(1, NUM_MOTORS + 1) if int(self.latest.get(f"m{m}_fault", 0)) != 0)
            rx_age_s = (now - self.last_stat_rx) if self.last_stat_rx > 0 else 999.0
            tx_age_ms = int((now - self.last_send) * 1000) if self.last_send > 0 else -1

            port = getattr(self.serial_port, "port", self.port_var.get())
            if rx_age_s > 1.5:
                self.status_var.set(
                    f"Connected: {port} | STALE {rx_age_s:.1f}s | active={active} | faults={fault_count}"
                )
            else:
                bus_txt = f"bus1={int(self.latest.get('bus1', -1))} bus2={int(self.latest.get('bus2', -1))}"
                self.status_var.set(
                    f"Connected: {port} | active={active} | {bus_txt} | engage={engage_mask} | faults={fault_count} | rx={int(rx_age_s * 1000)}ms | tx={tx_age_ms}ms"
                )
        finally:
            self.root.after(200, self._status_tick)

    def _plot_tick(self) -> None:
        if self.time_history:
            x = list(range(len(self.time_history)))
            for m in range(1, NUM_MOTORS + 1):
                pos_data = list(self.data_history[m]["pos"])
                temp_data = list(self.data_history[m]["temp"])
                fet_temp_data = list(self.data_history[m]["fet_temp"])
                torque_data = list(self.data_history[m]["torque"])

                detail = self.detail_plots.get(m)
                if detail is not None:
                    detail["pos_line"].set_data(x, pos_data)
                    detail["temp_line"].set_data(x, temp_data)
                    detail["fet_temp_line"].set_data(x, fet_temp_data)
                    detail["torque_line"].set_data(x, torque_data)

            if self.graph_canvases:
                canvas = self.graph_canvases[self._plot_canvas_cursor % len(self.graph_canvases)]
                canvas.draw_idle()
                self._plot_canvas_cursor += 1

        self.root.after(500, self._plot_tick)

    def _fault_tick(self) -> None:
        self.fault_text.delete("1.0", tk.END)

        active = int(self.latest.get("active", 0))
        self.fault_text.insert(tk.END, f"Control Active: {active}\n", "title")
        L = self.latest
        self.fault_text.insert(
            tk.END,
            f"CAN Bus1 (Left): {int(L.get('bus1', -1))}   CAN Bus2 (Right): {int(L.get('bus2', -1))}   "
            f"Engage Mask: {int(L.get('engage_mask', 0))}\n",
            "muted",
        )
        for tag, key_prefix in (("L", ""), ("R", "r")):
            self.fault_text.insert(
                tk.END,
                f"[{tag}] Shoulder XY: {L.get(key_prefix + 'sh_x', 0.0):+.3f}, {L.get(key_prefix + 'sh_y', 0.0):+.3f}   "
                f"Elbow XY: {L.get(key_prefix + 'el_x', 0.0):+.3f}, {L.get(key_prefix + 'el_y', 0.0):+.3f}\n",
                "muted",
            )

        for a, b in ((2, 3), (4, 5), (8, 9), (10, 11)):
            faulted = (int(L.get(f"m{a}_fault", 0)) != 0) or (int(L.get(f"m{b}_fault", 0)) != 0)
            self.fault_text.insert(
                tk.END,
                f"DIFF M{a}/M{b}: {'STOPPED (FAULT)' if faulted else 'RUNNING'}   ",
                "fault" if faulted else "ok",
            )
        self.fault_text.insert(tk.END, "\n")
        self.fault_text.insert(tk.END, "-" * 70 + "\n", "muted")

        fault_codes_seen = set()

        for m in range(1, NUM_MOTORS + 1):
            fault = int(self.latest.get(f"m{m}_fault", 0))
            mode = int(self.latest.get(f"m{m}_mode", 0))
            pos = self.latest.get(f"m{m}_pos", 0.0)
            temp = self.latest.get(f"m{m}_temp", 0.0)
            fet_temp = self.latest.get(f"m{m}_fet_temp", 0.0)
            torque = self.latest.get(f"m{m}_torque", 0.0)
            vel = self.latest.get(f"m{m}_vel", 0.0)
            engaged = int(self.latest.get(f"m{m}_engaged", 1))

            fault_codes_seen.add(fault)

            temp_state = "ok"
            temp_max = max(temp, fet_temp)
            if temp_max >= TEMP_CRIT_C:
                temp_state = "crit"
            elif temp_max >= TEMP_WARN_C:
                temp_state = "warn"

            tq_abs = abs(torque)
            torque_state = "ok"
            if tq_abs >= TORQUE_CRIT_ABS:
                torque_state = "crit"
            elif tq_abs >= TORQUE_WARN_ABS:
                torque_state = "warn"

            level = "FAULT" if fault != 0 else "OK"
            fault_desc = FAULT_CODE_MAP.get(fault, "unknown")
            if fault == 0:
                fault_detail = "ok"
            elif fault_is_limit(fault):
                fault_detail = f"limit state: {fault_desc}"
            else:
                fault_detail = f"hard fault: {fault_desc}"
            arm_tag = "L" if m <= 6 else "R"
            line = (
                f"M{m} ({arm_tag}) [{level}] engaged={engaged} mode={mode} fault={fault} "
                f"pos={pos:+.4f} rev vel={vel:+.4f} motor_temp={temp:.1f}C fet_temp={fet_temp:.1f}C torque={torque:+.4f}\n"
                f"   - fault detail: {fault_detail}\n"
            )
            base_tag = "fault" if fault != 0 else "ok"
            self.fault_text.insert(tk.END, line, base_tag)
            if temp_state != "ok":
                self.fault_text.insert(tk.END, f"   - TEMP {temp_state.upper()}\n", temp_state)
            if torque_state != "ok":
                self.fault_text.insert(tk.END, f"   - TORQUE {torque_state.upper()}\n", torque_state)

        self.fault_text.insert(tk.END, "-" * 70 + "\n", "muted")
        self.fault_text.insert(tk.END, "Fault Code Reference\n", "title")
        for code in sorted(fault_codes_seen):
            desc = FAULT_CODE_MAP.get(code, "Unknown (see moteus docs)")
            line = f"  {code}: {desc}\n"
            tag = "fault" if code != 0 else "ok"
            self.fault_text.insert(tk.END, line, tag)

        self.root.after(700, self._fault_tick)


def main() -> None:
    root = tk.Tk()
    app = GF3UsbControlGui(root)
    print(f"[SESSION] GUI log file: {app.log_path}", flush=True)

    def on_close() -> None:
        rec = getattr(app, "recorder", None)
        if rec is not None and rec.recording:
            rec.stop(ask_name=False)   # keep the take under its automatic name
        app._stop_camera_tracker()
        app._stop_bt3d_server()
        app._disconnect()
        app._close_log()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
