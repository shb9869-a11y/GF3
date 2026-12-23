# GF3 work log — branch `261210_shb`

By Hee-beom Son (with Claude) · 2026-12-10 to 2026-12-18
Base branch: `GF3_USBcontrol01` (`main` was not touched)

Goal: make the two-arm Teensy firmware (motors 1–12) and the PC control program
(camera tracking → simulator → real robot) complete enough to debug and run the robot on site in Hong Kong.

---

## 1. Motor layout (robot-hospital convention)

| Arm | CAN bus | Moteus ID | Firmware index |
|---|---|---|---|
| Left arm | Bus 1 | 1–6 | M1–M6 |
| Right arm | Bus 2 | 7–12 | M7–M12 |

- Joints: M1/M7 = shoulder forward/back (Z), M2·M3 / M8·M9 = shoulder X·Y, M4·M5 / M10·M11 = elbow differential (X twist, Y bend), M6/M12 = wrist.
- Motors 4–6 and 10–12: the Hong Kong robot uses C1 boards with 5008 or 4108 motors (chosen when running robot-hospital).
- Neck 13/14 is not implemented.
- Every motor goes through robot-hospital: firmware update (0x010100, moteus-fw-1.2.1) → config upload.
  Calibration runs without the external encoder; the zero is set after the motor is mounted on the robot.

## 2. Teensy firmware (`src/`, `platformio.ini`)

- Two-arm control: Bus 1 left arm, Bus 2 right arm. Right-arm IDs changed to 7–12 (`config.h`, comments too).
- `platformio.ini`: Moteus Arduino library 1.0.2 fetched from GitHub, Windows port auto-detect.
- M7 direction inverted: added `SingleMotorConfig.invert_direction`, `true` only for M7.
  Target, current value, telemetry and display all follow the same direction (`controlDirectionForMotor()`).
- The elbow external-encoder experiment (`motor_uses_external_encoder_primary=false`) was reverted.
- ⚠️ Compile and upload this branch's firmware with PlatformIO to confirm it.

## 3. Control program (`Host/usb_control_gui.py`)

Run:
```
C:\Users\woozo\moteus-env\Scripts\activate
cd C:\Users\woozo\Documents\GitHub\GF3\Host
python usb_control_gui.py
```

### Camera tracking
- Source: **BodyTracker3D** (default) / Webcam (MediaPipe).
  - BodyTracker3D: `~/Desktop/BodyTracker3D` (override with the `BODYTRACKER3D_DIR` environment variable).
    The control program starts the server itself (no window, log `server_from_gf3.log`) and stops it on exit.
    Uses 3D world landmarks from WebSocket `ws://127.0.0.1:8765`. Preview 960 px / JPEG 85.
- Both arms tracked at once (Drive arm default `LR`): robot left arm ← person's right arm, robot right arm ← person's left arm (mirrored).
- **Zero = T-pose (both arms stretched out to the sides).** The arms go down and up from there.
- Shoulder Y mapping (real robot: + = down / − = up):
  `Sh Y In Min` 20 (arm up) → −90, `Sh Y In Zero` 90 (T-pose) → 0, `Sh Y In Max` 180 (arm down) → +90.
- M1/M7 (forward/back): in 3D mode the swing comes from the arm's forward component; in 2D mode from on-screen foreshortening of the upper arm.
  Confidence < 0.55 → 0, rate limit (`Sh Z Max deg/s` 60), no backward motion by default (`Sh Z Allow Back` 0), `Sh Z Gain` −1.
  Holds 0 when the body turns sideways.
- Elbow: 2D/3D blend (more 3D weight when the arm points at the camera).
  **Elbow Y: 0 = straight, larger = more bent** (real robot convention, fixed 2026-12-23 — the robot bent when the person straightened).
- Wrist M6/M12 = **side-to-side tilt** (radial/ulnar deviation, toward thumb = +), from the hand landmarks
  (wrist, index, pinky) in the palm plane. 5° deadband, `Wrist Gain` 1.0, camera range ±30°.
- **Safety limits (2026-12-23):** every command sent to the Teensy is clamped to `SAFE_LIMITS`
  (M1 ±90, Sh X ±60, Sh Y ±90, El X ±60, El Y 0–100, wrist ±45) whatever the sliders or camera say,
  and camera-driven joints move no faster than `CAMERA_MAX_RATE` (60–120 °/s; wrist 60 °/s).
- **Calibrate T-pose** button: 3 s countdown → captures once the T-pose is held for 0.5 s (waits up to 10 s).
  Sets per-arm zero offsets, `Sh Y In Zero` and the swing reference length, and moves the sliders and simulator to the T-pose.

### Simulator (`Host/arm_simulator.py`)
- 3D view shaped like GF-3 (pole, chest, head, hands), display only.
- `SHOULDER_LIFT_SIGN = +1` (confirmed against the real robot on 2026-12-18).
- `ELBOW_STRAIGHT_AT = 0` (Elbow Y 0 = arm straight, matches the robot). Wrist drawn as side-to-side tilt.

## 4. robot-hospital (separate repository, not part of this branch)

Changes made on the laptop in `C:\Users\woozo\Documents\GitHub\robot-hospital`:
- Windows communication fixes, `retarget(can_id)`, drain timeout.
- `factory_reset_keep_id`: after `conf default` sets the ID to 1, the motor is reconnected at its original ID right away.
- During calibration the external-encoder settings are switched off briefly and restored afterwards (calibrating without the external encoder is the default).
- Motors 4–6 and 10–12: choose `small_c1_4108_24v` / `c1_5008_24v` (or pass `--profile`).
- Added the common layer `aux2_encoder_fix.cfg`; registry tags no longer collide.
- 52 tests pass.

Known issues (for 권병준's team):
- After calibration, verify shows one PLL value mismatch → treated as normal.
- `verify` without `--tag` prints "❌ None".
- Firmware upload sometimes stalls at "Writing config 0%" (power-cycle → check the ID → run again).
- Moteus faults 96–103 are "limit active" flags, but the Teensy code treats them as faults (not changed).

## 5. Still to do

- [ ] Compile and upload the Teensy firmware and check it (M7 inverted, right-arm IDs 7–12).
- [ ] Check directions on the robot: M1/M7 forward/back, Elbow Y 100 = straight.
- [ ] Reconnect the external encoders and check the elbow differential (without them: M4/M5, M10/M11 NaN + DIFF-STUCK).
- [ ] Motor 6: retest after reconnecting its fan (it overheated with the fan off). Finish setting up motors 12 and 7.
- [ ] Right-arm sign / zero / limit calibration.
- [ ] Clean up robot-hospital registry tags.

## 2026-12-23 — Motion recording and take editor
- Wrist gain default is now 8 (was 1).
- New `Host/motion_recorder.py`, opened from the control program:
  - **● Record / ■ Stop recording**: records 20 frames per second of the commanded pose (as sent, within the safety limits), the actual encoder pose (when connected) and the camera image with its overlay. On stop, you name the take. Saved in `Host/takes/<name>/` (not uploaded to GitHub).
  - **Takes** window: list of takes (rename, duplicate, delete, open folder); camera image and simulator view of each frame; joint graph; set In / Out; cut / copy / delete / paste frames (also between takes); undo; save; preview; **Play on robot** (moves slowly at 30°/s to the first frame, safety limits apply, camera stops driving the sliders while playing); **Export video** (camera | simulator side by side, MP4).
