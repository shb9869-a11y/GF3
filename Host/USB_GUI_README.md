# GF3 USB Wired Control GUI

## Overview
This GUI replaces XBee wireless control with USB serial control.
**Dual arm (branch `261210_shb`)**: Moteus ID follows robot-hospital (`robots.yaml`): left arm 1-6 on CAN bus 1, right arm 7-12 on CAN bus 2.

| Arm   | CAN bus | Moteus ID | Firmware / GUI name |
|-------|---------|-----------|---------------------|
| Left  | Bus 1 (CS=10) | 1-6 | M1-M6  |
| Right | Bus 2 (CS=9)  | 7-12 | M7-M12 |

Per arm: Z (M1/M7), Shoulder X/Y differential (M2-M3 / M8-M9), Elbow X/Y differential (M4-M5 / M10-M11), Wrist (M6/M12).
To test one arm only, set `ENABLE_LEFT_ARM` / `ENABLE_RIGHT_ARM` in `src/config.h`.
Right-arm motor signs/limits are copied from the left arm: check `r_shoulder_config`, `r_elbow_config`, `m7_config`, `m12_config` in `src/motor_control.cpp` on the real robot.

## Features
- Left and right arm panels side by side (sliders + Pos/Temp/Torque mini graphs per motor)
- Axis engage toggles, per-arm engage, master engage
- Center Pose (both), Copy L -> R, Copy R -> L
- Timeline editor stores both arms in every keyframe
- Camera tracker can drive L, R or both (LR)
- Fault/temperature/torque panel for M1-M12

## Firmware USB Commands
- `USBCTRL <10 left>` - left arm only (old single-arm GUI still works)
- `USBCTRL <10 left> <10 right>` - both arms, 20 values (new GUI sends this)
- `USBCTRLR <10 right>` - right arm only
  - 10 values = `z_pos_rev z_vel sh_x_rev sh_y_rev sh_vel el_x_rev el_y_rev el_vel w_pos_rev w_vel`
- `USBENGAGE <mask 0..4095>` (bit0-5 = M1-M6, bit6-11 = M7-M12)
- `USBENGAGEALL <0|1>`
- `USBSTREAM <0|1>`, `USBENABLE`, `USBDISABLE`, `USBSTOP`, `USBPING`, `USBHELP`
- Serial diagnostics (`home`, `rezero`, `scan`, `pid`, `stop`) cover both buses.

## Telemetry Line Format
Firmware streams one line every 200 ms:

`USBSTAT key=value key=value ...`

Includes `bus1`/`bus2` status, left axes (`sh_x`, `el_x` ...), right axes (`rsh_x`, `rel_x` ...),
and per-motor `m1_*` ... `m12_*` (pos, vel, temp, fet_temp, torque, mode, fault, engaged).

## XBee packet (for later)
23 data bytes: `data[0..9]` = left arm, `data[10..19]` = right arm (same layout, offset 10), `data[20..22]` = neck/reserved.

Warning thresholds used by GUI:
- Temperature warning: >=60 C
- Temperature critical: >=70 C
- Torque warning: abs(torque) >=4.0
- Torque critical: abs(torque) >=8.0

## Install (PC)
Use your Python environment and install:

- `pyserial`
- `matplotlib`

Example:

```bash
pip install pyserial matplotlib
```

## Run
From project root:

```bash
python3 Host/usb_control_gui.py
```

Automatic logging run (recommended for debugging):

```bash
Host/run_gui_with_auto_log.sh
```

This creates per-run logs in `Host/logs/gui_session_YYYYMMDD_HHMMSS.log`.

Then:
1. Select serial port (for example `/dev/ttyACM0`)
2. Click Connect
3. Adjust sliders
4. Monitor graphs and fault panel

## Notes
- Position sliders are in degrees in GUI, converted to revolutions before sending.
- Elbow Axis2 range is 0 to 100 deg.
- This GUI expects firmware with XBee parser disabled in main loop and USB command support enabled.

## Log Analysis
Analyze the latest GUI session log:

```bash
python3 Host/analyze_gui_session_log.py
```

Analyze a specific log file:

```bash
python3 Host/analyze_gui_session_log.py --log Host/logs/gui_session_YYYYMMDD_HHMMSS.log
```
