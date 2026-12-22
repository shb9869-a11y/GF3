"""Convert config keys for the firmware version.

Most studio cfg files were written in the firmware 263 (0x0107) to 268 (0x010c) era.
Newer firmware renamed some keys or changed their units, so using old values as-is causes
  - missing keys → rejected by the device (moteus_tool --write-config skips them silently)
  - keys with new units → the value is accepted but behaves differently
Here we port, with the same formulas, only those mjbots moteus_tool FirmwareUpgrade rules
whose keys actually appear in the studio cfg files.

Write  # conf-version: 0x010c  at the top of a cfg file to interpret it for that version.
Without it the profile's conf_version is used (default 0x0107 = 263).
"""
from __future__ import annotations

import re
from collections import OrderedDict

VERSION_RE = re.compile(r"#\s*conf-version:\s*(0x[0-9a-fA-F]+|\d+)")
DEFAULT_CONF_VERSION = 0x0107


def header_version(text: str) -> int | None:
    m = VERSION_RE.search(text)
    if not m:
        return None
    v = m.group(1)
    return int(v, 16) if v.lower().startswith("0x") else int(v)


def _f(x: str) -> float:
    return float(x)


def _num(x: float) -> str:
    return f"{x:.6g}"


def translate(values: "OrderedDict[str, str]", old: int, new: int | None) -> tuple["OrderedDict[str, str]", list[str]]:
    """Adapt values written for version old to a device on version new. Returns (values, notes). new None → unchanged."""
    notes: list[str] = []
    if new is None or new <= old:
        return OrderedDict(values), notes
    v = OrderedDict(values)

    def rename(old_key, new_key, value):
        items = list(v.items())
        idx = [k for k, _ in items].index(old_key)
        items[idx] = (new_key, value)
        v.clear()
        v.update(items)

    # 0x010a: max_power_W became relative to the PWM frequency
    if new >= 0x010a and old <= 0x0109 and "servo.max_power_W" in v:
        old_p = v["servo.max_power_W"]
        if old_p.lower() != "nan":
            pwm = _f(v.get("servo.pwm_rate_hz", "40000"))
            v["servo.max_power_W"] = _num(_f(old_p) * pwm / 40000)
            notes.append(f"servo.max_power_W {old_p} → {v['servo.max_power_W']} (0x010a, at PWM {pwm:g}Hz)")

    # 0x010b: derate temperature → margin
    if new >= 0x010b and old <= 0x010a:
        if "servo.derate_temperature" in v:
            fault = _f(v.get("servo.fault_temperature", "75"))
            margin = _num(fault - _f(v["servo.derate_temperature"]))
            notes.append(f"servo.derate_temperature {v['servo.derate_temperature']} → servo.temperature_margin {margin}")
            rename("servo.derate_temperature", "servo.temperature_margin", margin)
        if "servo.motor_derate_temperature" in v:
            d = v["servo.motor_derate_temperature"]
            fault = v.get("servo.motor_fault_temperature")
            if fault is not None and d.lower() != "nan" and fault.lower() != "nan":
                margin = _num(_f(fault) - _f(d))
                notes.append(f"servo.motor_derate_temperature {d} → servo.motor_temperature_margin {margin}")
                rename("servo.motor_derate_temperature", "servo.motor_temperature_margin", margin)
            else:
                del v["servo.motor_derate_temperature"]
                notes.append("servo.motor_derate_temperature removed (no fault temperature)")

    # 0x010c: pll_filter_hz meaning changed (same behaviour = ×2.48)
    if new >= 0x010c and old <= 0x010b:
        for k in list(v):
            if re.fullmatch(r"motor_position\.sources\.\d+\.pll_filter_hz", k):
                nv = _num(_f(v[k]) * 2.48)
                notes.append(f"{k} {v[k]} → {nv} (0x010c, ×2.48)")
                v[k] = nv

    # 0x010e: pid_dq → pid_dq_hz / max_current_desired_rate
    if new >= 0x010e and old <= 0x010d:
        if "servo.pid_dq.max_desired_rate" in v:
            rename("servo.pid_dq.max_desired_rate", "servo.max_current_desired_rate",
                   v["servo.pid_dq.max_desired_rate"])
            notes.append("servo.pid_dq.max_desired_rate → servo.max_current_desired_rate")
        for k in ("servo.pid_dq.kp", "servo.pid_dq.ki"):
            if k in v:
                del v[k]
                notes.append(f"{k} removed (from 0x010e calibration computes it from servo.pid_dq_hz)")
    return v, notes
