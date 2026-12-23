# 🏥 Robot Hospital 2.0 (robot-hospital)

A tool for the seoul-open-media studio's moteus actuators: **set up a motor with one command, check that the settings really went in, and keep a history for every device.**

**Setting up a motor in the field? Read [MANUAL.md](MANUAL.md)** — checklist, every step, how long it takes, what to do when it stops.

It gathers the procedures and setting values that were scattered across Slack `#moteus-hospital`, `#project-gf3`, the Media City channels and others into one place.

## Why

| Recurring problem | What this tool does |
|---|---|
| The setup procedure differed slightly in every thread (flash → conf → calibrate → conf.sh → tview…) | `hospital setup` runs the same steps in the same order every time |
| "The backed-up settings were the values from before the update" (2025-06) | Automatic backups before and after. After saving, **every value is read back and compared** |
| `moteus_tool --write-config` succeeds even when lines are rejected (e.g. `servo.i_gain` in the 268 upgrade) | If even one key is rejected, it **stops without saving** |
| Forgetting `conf write` loses the values on reboot | The tool saves and verifies by itself |
| Nobody knows which motor is in which robot or what firmware it has | Tag (ACT-0001…) registry + event history |
| On site, people search Slack for the fault number | `hospital diag` explains the fault cause in plain words |
| The manual is rewritten at every handover | This repository is the manual |

## Install (studio laptop, Ubuntu)

```bash
source ~/myenv/bin/activate          # existing moteus virtual environment
cd ~/Documents/GitHub/robot-hospital
pip install -e .
hospital --help
```

To practise without hardware, add `--sim` before any command.

```bash
hospital --sim setup --id 1 --profile middle_2026 --layer diff_left -y
```

## 🆕 Desktop app (Windows / macOS)

A window with buttons instead of commands. It does the same as the `hospital` command.

- **Windows:** double-click `apps\install_windows.bat` → a **Robot Hospital** icon appears on the desktop
- **macOS:** in Terminal run `bash apps/install_mac.command` → **Robot Hospital.app** appears on the desktop
  (if macOS warns the first time, right-click → Open. Needs a Python with tkinter: the python.org installer is recommended)

The install scripts use the `~/moteus-env` virtual environment (created if missing) and install `robot-hospital` and `moteus-gui`.
In the window: pick the port → robot map / motor number (or a direct id and profile) → **Start setup**. There are also Verify, Fix ID, Open tview and Show map buttons.
Practise without hardware: `HOSPITAL_SIM=1 python -m hospital.gui`

## 🆕 Motor left on another number (2026-12-22)

A motor that was interrupted right after a factory reset (conf default), or still has an old number, does not answer on its intended number.
`setup` now **finds such a motor on the bus, sets its number back** and continues (the "ID recovered" step).
To only fix the number (with one motor connected):

```bash
hospital --fdcanusb COM7 fixid --id 7
```

## 🆕 C1 settings fix (2026-12-22)

`small_c1_4108_24v`, `c1_5008_24v`:
- On C1, conf default in the new firmware (0x010100) turns on a UART on aux2 pin 3. It collides with the external encoder I2C and gave **fault 42**
  → added `aux2.uart.mode 0`, `aux2.pins.3.mode 0`
- `max_current_A` 33.25 (the value the C1 firmware clamps to), `sources.0.pll_filter_hz` 1000 (the value calibration writes) → the read-back check passes
- Note: the official C1 spec is 20 A peak / 5 A continuous (14 A with cooling). The new firmware's FET junction temperature protection (limit 106) can reduce the current further

## 🆕 Firmware rule: always the latest

Every profile defaults to `firmware: latest`. `hospital setup` does the following.

1. From the GitHub `mjbots/moteus` releases it picks **firmware releases only** and downloads the newest `.elf`. The same repository also has `python/v1.1.3`, `rust/v0.5.5` and `cpp/v1.0.0` tags, so the generic "latest" would pick a release that is not firmware. Two firmware tag formats have been used.
   - old: `0.1-20250920` — the 263/268 era the studio used
   - current: `firmware/v1.2.1` — from v1.0.0
   Pre-releases such as `-rc.1` are excluded.
2. If the device firmware is older, it asks whether to update, uploads, and checks the version afterwards.
3. If it is already the latest, it moves on.

```bash
hospital firmware update          # download in advance while online (~/.cache/robot-hospital/firmware)
hospital firmware list            # downloaded files and versions
hospital setup ... --offline      # no internet on site: use the newest .elf from the cache or ~/Downloads
hospital setup ... --keep-firmware   # exception to the rule: keep the current version (recorded in the history)
hospital setup ... --flash latest    # flash the latest firmware again regardless of version
```

`diag` marks motors older than the last latest version seen with ⚠️. Versions are shown together with the decimal numbers the studio uses (e.g. `0x010c (268)`, the latest looks like `0x010200 (v1.2.0)`).

```bash
hospital firmware releases        # attachment names per release (to see whether there are per-board .elf files)
```

In releases with separate per-board `.elf` files, the file is chosen by `board:` (r4 / c1) in `profiles.yaml`. **If neither a matching board file nor a common file exists, it stops instead of picking any file** — another board's firmware must not be flashed. In that case check the attachment names and fix `board:`, or give the file with `--flash <file>`.

Releases contain both the firmware and the **bootloader**. Actual names confirmed on the mjbots Discord:

```
20260121-moteus-c37aeed0e617c2bbb261b592f16ef0d44f491e14.elf      ← firmware
20260121-bootloader-c37aeed0e617c2bbb261b592f16ef0d44f491e14.elf  ← bootloader
```

The bootloader must never be flashed as firmware, so only files with `-moteus-` in the name are picked and files with `bootloader` are excluded.

> **Not yet confirmed:** the attachment names under the new `firmware/v1.2.x` tags have not been seen directly (the GitHub API was blocked in this work environment and nothing has been posted on Discord yet). The names above follow the old `0.1-YYYYMMDD` releases. Please run `hospital firmware releases` once on the studio laptop to check.

### Settings survive firmware changes: automatic conversion

Most studio cfg files were written in the 263–268 era. Newer firmware renamed some keys or changed units, and `moteus_tool --write-config` **silently skips keys that do not exist**. So this tool reads the device firmware version and converts the values with the same formulas as the official mjbots upgrade rules.

| Firmware | What changed | Conversion |
|---|---|---|
| 0x010a~ | `servo.max_power_W` became relative to the PWM rate | × PWM/40 kHz (×1.5 at 60 kHz) |
| 0x010b~ | `servo.derate_temperature`, `motor_derate_temperature` removed | `temperature_margin`, `motor_temperature_margin` = fault − derate |
| 0x010c~ (268) | `pll_filter_hz` definition changed | × 2.48 |
| 0x010e~ | `servo.pid_dq.*` → `pid_dq_hz`, `max_current_desired_rate` | renamed; kp/ki left to calibration |

- Check the conversion: `hospital show-profile middle_2026 --firmware 268`
- For a cfg tuned directly on new firmware that must not be converted, write `# conf-version: 0x010c` (for example) on the first line.

## 🆕 GF3 settings per motor number (`profiles/robots.yaml`)

Sign, gear ratio and PID differ per motor number, so giving just the number picks the right profile and layers automatically.

```bash
hospital map gf3                         # table of the 14 motors
hospital setup --robot gf3 --motor 4     # CAN id 4, small_c1_4108_24v + sign_neg + ratio_direct
hospital diag --robot gf3                # compare all 14 with the map
```

The reference is the Google Sheet "GF3 motor sign and output ratio" (2026-07-11). Records that disagree with each other are collected in the "needs checking" tab of the shared sheet "Motor setting parameters".

## Common commands

### 1. Set up a new motor (one click)

```bash
# GF3 left differential, medium actuator, low-vibration PID
hospital --fdcanusb /dev/ttyACM0 setup --id 4 --profile middle_2026 \
    --layer diff_left --layer lownoise \
    --where "GF3 left shoulder" --project 2027-hongkong

# start from the firmware
hospital setup --id 1 --profile small_2023 --flash ~/Downloads/20250920-moteus-....elf
```

The steps are as follows. Each step shows ✅ / ⚠️ / ❌.

1. Pre-check: voltage, faults, thermistor, firmware
2. **Backup before**: `registry/backups/<tag>/..._before.cfg`
3. Firmware upload (when older than the latest, or with `--flash`)
4. Factory reset (only with `--factory-reset`: `conf default`, then the CAN id is put back. moteus switches to id 1 the moment it gets `conf default`, so the tool talks to id 1, sets the original id, saves and returns to the original id — connect only one motor to the bus)
5. Write common settings → save
6. **Calibration**: asks first "is it detached from the robot?"
7. Write individual settings (PID, direction, gear ratio) → save
8. External encoder zero (only with `--zero`; same as the old `zero.sh`)
9. **Read-back check**: every value set is read back from the device and compared
10. Drive test: same as tview `d pos nan 0.1 5`. Checks the travel and faults
11. Backup after, registry update, history record

Add `-y` to run without questions. Use `--no-calibrate` or `--no-move` to skip calibration or the drive test.

### 2. On-site diagnosis (read only, changes nothing)

```bash
hospital diag --ids 1-6                              # voltage, faults, temperature, firmware
hospital diag --ids 1-6 --project 2027-hongkong      # + find values that differ from the registry
```

Example output:
```
── id 1 (ACT-0001)
   ℹ️  mode: fault
   ❌ fault 33 motor driver fault — Usually a voltage drop … Check battery level, power cable and DC-DC.
   ⚠️  voltage 11.8V < minimum 22.0V
   ⚠️  1 setting(s) differ from the registry: servo.pid_position.kp=20(expected 10)
```

### 3. Verify · backup · restore

```bash
hospital verify --tag ACT-0001                   # compare with the registry
hospital verify --id 3 --profile small_2023 --layer diff_right
hospital backup --id 3 --tag ACT-0003
hospital restore --id 3 --tag ACT-0003 --file registry/backups/ACT-0003/..._before.cfg
```

> A backup dump contains the CAN id and calibration values. Restore it **only to the same motor**. To set up a different motor, use `setup`.

### 4. Device registry

```bash
hospital devices list --project 2027-hongkong
hospital devices show ACT-0001                   # details + recent history
hospital devices set ACT-0001 status=repair notes="magnet mount lifted"
```

`status`: `active` (in use) · `spare` · `repair` (being repaired) · `retired`

### 5. XBee check

```bash
hospital xbee --port /dev/ttyUSB0 --expect BD=7 DH=0 DL=0
```

Tries baud rates such as 9600 / 115200 in turn. Reads firmware, PAN ID, role, baud rate and destination address and compares them with the expected values. Nothing is changed.

## Profiles (`profiles/`)

| Profile | For | Optional layers |
|---|---|---|
| `small_2023` | small geared (gear ratio 0.018307) | `sign_neg` `sign_pos` `ratio_direct` `pid_direct` |
| `middle_2026` | medium MJ5208 (conf_middle) | `sign_neg` `sign_pos` `lownoise` `v12` |
| `small_c1_4108_24v` | GF3 elbows/wrists 4008/4108 + C1 | `sign_neg` `sign_pos` `ratio_direct` `pid_direct` |
| `gf3_neck_2025` | GF3 neck 13 & 14 | `sign_neg` `sign_pos` |
| `gf3_arm_2024` | (archive) GF3 2024 settings | `sgn_*` `shoulder_z` … |
| `c1_5008_24v` | 5008 + C1 (Aha; alternative for GF3 elbows/wrists) | `sign_neg` `sign_pos` `ratio_direct` `pid_direct` |

- Layers are applied top to bottom (later values win). Each cfg file starts with **the source Slack channel and date**.
- Show the merged final values: `hospital show-profile small_2023 --layer ratio_direct --layer pid_direct`
- If you tune a new PID, don't just change it in tview. **Make a new layer file, add it to `options` in `profiles.yaml`** and commit it so the next person uses the same values.

## For the team to decide before first use

1. ~~Port the C1 values~~ (done 2026-12-18: `Moteus2026/conf/4108_C1_24V`, `5008_C1_24V` → `small_c1_4108_24v.cfg`, `c1_5008_24v.cfg`. The calibration logs in the same folder are firmware 0x010e, so `# conf-version: 0x010e` was added and no unit conversion is done). For GF3 4–6 and 10–12, `setup --robot gf3 --motor N` asks to choose 4108 / 5008 (or pass `--profile`).
2. **Check Aha T4_CanFd compatibility.** In 2024 the firmware was lowered to 263 for T4_CanFd control. Before applying the latest-firmware rule, check driving with one Aha motor first.
3. **Label the motors.** Starting with the motors in use, put number stickers such as `ACT-0001` on them and register them with `hospital setup` or `devices set`.
4. Put this folder in the team GitHub repository and **commit `registry/` too**. The registry and history are the record.

## Fault (error) codes

`hospital diag` shows the explanation below together with the fault number. It is also listed here as a table so it can be read on site without a laptop. This is the tview `fault` value (register `0x00f`).

| Code | Name | Meaning | Check on site | Firmware note |
|---:|---|---|---|---|
| 32 | calibration failed | magnet not read during calibration | magnet mount lifted, gap, no load | |
| 33 | motor driver fault | usually a voltage drop | battery level, power cable, DC-DC capacity | "slip exceeded" in the Slack note is wrong |
| 34 | over voltage | bus voltage > `max_voltage` | regenerative voltage on hard braking, `max_voltage` | |
| 35 | encoder fault | encoder reading does not match the magnet | encoder wiring, magnet position | |
| 36 | motor not configured | motor not calibrated | calibrate with `hospital setup` | |
| 37 | PWM cycle overrun | internal firmware error | firmware version | |
| 38 | over temperature | driver (FET) temperature exceeded | load, PID gains, ventilation | before v1.2.0 motor over-temperature was also 38 |
| 39 | start outside limit | control started outside the position limits | zero offset, `min`/`max` (usually nan) | |
| 40 | under voltage | voltage too low | battery charge, power supply | |
| 41 | config changed while running | settings changed while running | stop, then command again | |
| 42 | theta invalid | commutation encoder invalid | internal encoder, calibration state; on C1 the aux2 UART must be off | |
| 43 | position invalid | output encoder invalid | external encoder (aux2), I2C wiring | |
| 44 | driver enable failed | gate driver cannot be enabled | check hardware, replace the board | |
| 45 | stop position deprecated | old-style stop position used | change the command style | |
| 46 | timing violation | internal timing constraint violated | firmware version | |
| 47 | BEMF without accel limit | BEMF used without an accel limit | `servo.bemf_feedforward_override` | |
| 48 | invalid limits | `min`/`max` out of range | `min`/`max` values and gear ratio | |
| 49 | position error exceeded | position error above the limit | mechanical binding, PID, load | |
| 50 | velocity error exceeded | velocity error above the limit | mechanical binding, too fast a command | |
| 51 | FET junction over temperature | estimated junction temperature exceeded | 1 minute since power-on?, load | new in v1.2.0; limit 106 while limiting |
| 52 | motor over temperature | motor temperature exceeded | `thermistor_ohm` 47000, thermistor wiring | from v1.2.0 (38 before) |

The ones seen most on site are **33** and **38 / 52**.

- **33** is called "driver fault", so it looks like a broken board, but it is mostly a **power** problem. Check the battery and cables first.
- **38 and 52** depend on the firmware version. From v1.2.0 motor over-temperature is reported separately as 52; before that both were 38.

### Modes (register `0x000`)

The value `hospital diag` reports as e.g. "mode: fault"; tview shows the same number.

| Value | Meaning | Value | Meaning |
|---:|---|---:|---|
| 0 | stopped (writing it clears faults) | 10 | position |
| 1 | fault | 11 | timeout |
| 2–4 | enabling / calibrating | 12 | zero velocity |
| 5 | PWM | 13 | stay within |
| 6–8 | voltage / FOC / DQ | 14 | measure inductance |
| 9 | current | 15 | brake |

## Good to know

- A Slack note from 2026-01 says "Fault 33 = slip tolerance exceeded", but in the official docs 33 is a **motor driver fault (usually a voltage drop)**. The 33 on the Media City Aha, which ran on 12 V, was most likely caused by the power side as well.
- Calibrate without load; if the settings use the external encoder as the output source, calibrate with the encoder attached (#project-gf3 2026-01-21, #moteus-hospital 2024-07-04).
- Without `servo.motor_thermistor_ohm 47000` the motor temperature reads wrong. diag warns about it.

### What changed in the latest firmware (v1.2.x) — from the official release notes

- **The motor over-temperature fault code changed from 38 to 52.** Notes or code that treat 38 as motor over-temperature need fixing. This tool's fault table explains both cases.
- **A FET junction temperature estimator was added** (fault 51, limit code 106, settings `servo.fet_junction_*`). For **about 1 minute after power-on the estimate is not settled and peak current is limited**. In shows and exhibitions that must move right after power-on, the torque can feel weak at first. Setting `servo.fet_junction_hot_start` to false starts from the board thermistor instead, but it weakens the protection, so it is a team decision.
- **v1.2.1 fixed a bug where CAN-FD replies were lost or truncated** when a reply started in the last 22 bytes of a 64-byte frame. This may be related to the CAN communication errors seen on GF3 — one more reason to update.
- A pull-up mode was added for moteus-c1 aux1 pins. The studio uses aux2 for external encoders, so there is no immediate effect.

## Layout

```
hospital/        tool code (cli, ops=procedures, link=motor communication/virtual motor, firmware=latest firmware,
                 compat=per-version key conversion, cfg, registry, faults, xbee, gui=desktop app)
apps/            desktop app installers (Windows / macOS) and icon
profiles/robots.yaml  per-robot motor number map (GF3)
profiles/        profiles.yaml + layers/*.cfg
registry/        devices.yaml (registry), history/*.jsonl (history), backups/ (setting dumps)
tests/           pytest — scenarios checked on a virtual motor without hardware
```

```bash
pip install pytest && pytest -q
```

## Ideas for next steps

- Print QR labels for tags (`devices label ACT-0001`)
- Add boards such as the T4 CanFD and SMA controller to the registry too (`--tag-prefix BRD`)
- Auto-generate a packing list per project: registry `project` + spare count
