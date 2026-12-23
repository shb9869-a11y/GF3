# Robot Hospital — field manual

How to set up one moteus motor from start to finish, what you will see at each step, how long it takes,
and what to do when it stops. For background, profiles and fault codes see `README.md`.

---

## 0. Before you start (checklist)

- [ ] **Only one motor** is connected to the CAN adapter (fdcanusb). Two motors on the bus get mixed up.
- [ ] The motor is **detached from the robot (no load)** — it turns during calibration.
- [ ] Power is on: **24 V** (diag shows 22 V or more). Fault 33 / 40 usually mean weak power.
- [ ] The fdcanusb USB cable is plugged into the laptop.
- [ ] **tview and GF3 Control are closed** — they use the same port.
- [ ] You know the motor number (GF3: 1–14, see `hospital map gf3`).
  For 4–6 and 10–12, you know whether it is a **4108** or a **5008**.

## 1. Start

### With the app
GF3 Lab → **① Motor setup**. Or the Robot Hospital desktop icon.

1. **Connection**: pick the port (the fdcanusb one). Press **Show connected motors (diag)** — the motor must appear.
2. **Motor**: **Robot map → gf3**, motor number. For 4–6 / 10–12 pick the profile (4108 or 5008).
3. **Options**: keep **Factory reset first** ticked.
4. **▶ Start setup** → OK.

### With commands (Windows PowerShell)
```powershell
Set-ExecutionPolicy -Scope Process Bypass
C:\Users\<you>\moteus-env\Scripts\Activate.ps1          # or GF3\lab\.venv\Scripts\Activate.ps1
cd <folder>\robot-hospital
hospital --fdcanusb COM7 diag --ids 1-14                  # 1. is the motor there?
hospital --fdcanusb COM7 setup --robot gf3 --motor N --factory-reset --yes
```
Add `--profile c1_5008_24v` for a 5008 in positions 4–6 / 10–12 (the default there is 4108).
macOS / Linux: the port looks like `/dev/cu.usbmodem…` / `/dev/ttyACM0`.

## 2. What happens, step by step

Each step prints **▶ step …** when it starts and **✅ / ⚠️ / ❌ step** when it ends.
While a slow step waits for the motor you see `… still waiting for the motor (… s)` every 5 s — that is normal.

| # | Step | Takes | What it does | If it stops here |
|---|---|---|---|---|
| — | ID recovered | 0–30 s | the motor was on another number (e.g. 1 after a reset); it is found and renumbered | "several motors answered" → unplug the others. "nobody answers" → power / CAN cable / termination |
| 1 | Pre-check | 1 s | voltage, temperature, faults, firmware | ⚠️ is fine. Low voltage → fix power first |
| 2 | Backup before | up to 2 min | saves the current settings to `registry/backups/<tag>/` | power-cycle, run again |
| 3 | Firmware | 1–3 min | uploads the latest firmware if older | **stopped after 5 min** → power-cycle the motor, run again |
| 4 | Factory reset | a few s | `conf default`, then puts the CAN id back | see "ID recovered" |
| 5 | Common settings | a few s | writes the profile values | "rejected" → wrong profile for this board/firmware |
| 6 | Calibration | 30–90 s | motor turns; measures resistance, inductance, encoder | **stopped after 4 min** → power-cycle, run again. Fault 32 → magnet; 33 → power |
| 7 | Individual settings | a few s | sign, gear ratio, PID for this position | — |
| 8 | External encoder zero | — | only with `--zero` (after mounting on the robot) | — |
| 9 | Read-back check | up to 2 min | reads every value back and compares | a mismatch list → send it to the team |
| 10 | Status after | 1 s | voltage, temperature, faults again | — |
| 11 | Drive test | ~3 s | turns slowly like tview `d pos nan 0.1 5` | ❌ fault → see the fault number; small travel → binding / weak torque |
| 12 | Backup after + record | up to 2 min | saves the final settings and the history | — |

The end is either **🎉 Done** or **🩺 Problems found** with the failing step marked ❌.

### Nothing can hang forever any more
- Firmware upload is stopped after **5 min**, calibration after **4 min**, other moteus_tool calls after **3 min**.
  You get a message telling you to power-cycle and run again.
- Waiting for an answer that never comes ends after a few seconds. Reading all settings (backup, read-back) is slow on
  Windows and may take 1–2 min; it prints "still waiting" every 5 s and gives up after 2 min.
- If a step really seems frozen with no "still waiting" line for over a minute: press **■ Stop** in the app
  (or `Ctrl+C` in PowerShell), power-cycle the motor and run the same command again. Setup is safe to repeat.

### tview from the app
- **tview (this motor)** opens the motor number chosen above.
- **tview (all motors)** finds every motor on the bus and opens them all (several motors may be connected for this).
- Close tview before running setup again — they share the port.

## 3. After setup

1. Label the motor with its tag (e.g. `ACT-0035`) — shown at the top of the setup output.
2. Mount it on the robot.
3. Set the zero with the joint in its zero pose (GF3: arms out, T-pose):
   `hospital --fdcanusb COM7 zero --id N --tag ACT-xxxx`  (only for motors with an external encoder)
4. Check with the robot program (GF3 Lab → ② Control experiment).

## 4. Common situations

| Situation | Do this |
|---|---|
| "cannot open the CAN adapter" | wrong port name, USB unplugged, or **tview / GF3 Control is open** — close it |
| The motor does not answer at all | one motor only, power on, CAN cable both ends, then `hospital --fdcanusb COM7 fixid --id N` |
| Motor number wrong after an interrupted setup | run setup again — it finds and fixes the number; or `fixid` |
| Fault 42 after setup on a C1 board | old profile — update this folder (C1 fix 2026-12-22) and run setup again with factory reset |
| Fault 33 / 40 | power: battery, cable, supply |
| Fault 106 shown as a "limit" | not a fault: C1 FET temperature protection limiting current (≈1 min after power-on) |
| Weak torque on C1 | C1 peak current is about 20 A — that is the board's limit |
| Read-back shows 1–2 mismatches | send the list; usually harmless (values the firmware clamps) |
| Need the old settings back | `hospital --fdcanusb COM7 restore --id N --tag ACT-xxxx --file registry/backups/ACT-xxxx/…_before.cfg` (same motor only) |

## 5. One-page card

```
1  one motor · no load · 24 V · tview closed
2  hospital --fdcanusb COM7 diag --ids 1-14
3  hospital --fdcanusb COM7 setup --robot gf3 --motor N --factory-reset --yes
      (+ --profile c1_5008_24v for a 5008 at 4–6 / 10–12)
4  wait for 🎉 Done   (stuck? Ctrl+C → power-cycle → same command again)
5  label · mount · zero · test
```
