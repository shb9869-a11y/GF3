# GF3 Lab — start here

Everything needed to set up GF3's motors and run control experiments, in one folder and one window.

| Part | What it is | Folder |
|---|---|---|
| **GF3 Lab** | the window you start from | `lab/gf3_lab.py` |
| **Robot Hospital** | sets up one moteus motor at a time: firmware → config → calibration → check | `lab/robot-hospital/` |
| **GF3 Control** | moves the robot: sliders, simulator, camera tracking | `Host/usb_control_gui.py` |
| **BodyTracker3D** | camera tracking (one webcam → 3D body) used by GF3 Control | `lab/BodyTracker3D/` |
| **Teensy firmware** | the program on GF3's main board | `src/`, `platformio.ini` |

## 1. Install (once)

1. Download this repository: on GitHub press **Code → Download ZIP** and unzip it, or `git clone`.
   Use branch **`261210_shb`**. Put the folder somewhere simple, e.g. `Documents\GF3`.
2. Run the installer:
   - **Windows:** double-click **`INSTALL_WINDOWS.bat`**
   - **macOS:** double-click **`INSTALL_MAC.command`** (if it does not open: right-click → Open, or in Terminal `bash INSTALL_MAC.command`)
3. Wait. The first install downloads several hundred MB (Python 3.12 if missing, motor tools, camera AI). 10–20 minutes is normal.
4. A **GF3 Lab** icon appears on the desktop.

Running the installer again is safe — it repairs whatever is missing.

## 2. Use

Double-click **GF3 Lab**. The right side shows what is installed (✔ / ✘) and which USB devices are plugged in.

### ① Motor setup (Robot Hospital)
For a new or replaced motor.
1. Connect **only that one motor** to the CAN adapter (fdcanusb) and power it. Detach it from the robot (no load) — it turns during calibration.
2. In Robot Hospital: pick the port, choose **Robot map → gf3 → motor number** (1–14). For 4–6 and 10–12 choose 4108 or 5008.
3. Press **▶ Start setup** and follow the log. It ends with ✅ or tells you what is wrong.
   - "ID recovered" means the motor was on another number and was fixed automatically.
   - If a motor will not answer at all, use **Fix ID**.

### ② Control experiment (GF3 Control)
1. Connect the Teensy (GF3 main board) by USB and power the robot.
2. Press **② Control experiment**, choose the Teensy port and connect.
3. Camera tracking: source **BodyTracker3D** (default). It starts by itself; the first start takes ~20 s.
   Press **Calibrate T-pose**, stand with both arms out to the sides for 3 s — that is zero.

### tview
Low-level view of one motor. Pick the CAN adapter port under *tview port* first. Close tview before running Robot Hospital (they share the port).

### Upload Teensy firmware
Compiles `src/` and uploads it to the Teensy. Close GF3 Control first. The first time PlatformIO downloads its tools (several minutes).

## 3. When something is wrong

| Problem | Do this |
|---|---|
| ✘ next to a part in GF3 Lab | press **Check / repair environment** |
| Camera window does not appear | wait 20 s; then **Check / repair environment**; check the webcam is not used by another app |
| Motor setup stops with fault 42 | update this folder (newest Robot Hospital has the C1 fix) and run setup again with factory reset |
| Motor does not answer | only one motor connected? power on? then **Fix ID** in Robot Hospital |
| Fault 33 | almost always power: battery / cable / power supply |
| Weak torque on C1 boards | C1 peak is ~20 A; right after power-on the FET temperature limit (106) cuts current for ~1 min |

**Field manual for motor setup (every step, timings, what to do when it stops): `lab/robot-hospital/MANUAL.md`.**
Fault codes and more: `lab/robot-hospital/README.md`. History of this work: `WORKLOG_261210_shb.md`.

## Folder layout

```
GF3/
├─ INSTALL_WINDOWS.bat / INSTALL_MAC.command   ← run once
├─ lab/
│  ├─ gf3_lab.py              the launcher window
│  ├─ requirements-lab.txt    packages for lab/.venv
│  ├─ robot-hospital/         motor setup tool (CLI: hospital ..., app: python -m hospital.gui)
│  ├─ BodyTracker3D/          camera tracking server + models
│  └─ .venv/ , BodyTracker3D/.venv/   created by the installer (not in git)
├─ Host/                      GF3 Control program + simulator
└─ src/, platformio.ini       Teensy firmware
```
