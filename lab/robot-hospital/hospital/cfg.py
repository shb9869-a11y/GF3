"""Read, merge and compare moteus config files (cfg).

Both formats are read:
  - write format:  conf set servo.pid_position.kp 6
  - dump format:   servo.pid_position.kp 6        (moteus_tool --dump-config output)
'conf write' lines and comments (#) are ignored. The tool saves by itself.
"""
from __future__ import annotations

import math
from collections import OrderedDict
from pathlib import Path

# Values in a dump that differ per device and must not be copied to another device
DEVICE_SPECIFIC_PREFIXES = (
    "id.",                      # CAN ID — loading a dump onto another motor would overwrite its ID
    "motor.poles",              # calibration result
    "motor.offset",
    "motor.resistance_ohm",
    "motor.v_per_hz",
    "motor.Kv",
    "motor.phase_invert",
    "motor.cogging",
    "motor_position.sources.0.offset",
    "motor_position.sources.1.offset",  # external encoder zero
)


def parse_lines(text: str) -> "OrderedDict[str, str]":
    out: "OrderedDict[str, str]" = OrderedDict()
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if line == "conf write" or line == "conf-write":
            continue
        parts = line.split()
        if parts[:2] == ["conf", "set"]:
            parts = parts[2:]
        if len(parts) < 2:
            raise ValueError(f"cannot parse line: {raw!r}")
        key, value = parts[0], " ".join(parts[1:])
        out.pop(key, None)  # keep the position of the later value
        out[key] = value
    return out


def load(path: Path) -> "OrderedDict[str, str]":
    return parse_lines(Path(path).read_text(encoding="utf-8"))


def merge(*layers: "OrderedDict[str, str]") -> "OrderedDict[str, str]":
    out: "OrderedDict[str, str]" = OrderedDict()
    for layer in layers:
        for k, v in layer.items():
            out.pop(k, None)
            out[k] = v
    return out


def render(values: "OrderedDict[str, str]", with_write: bool = True) -> str:
    lines = [f"conf set {k} {v}" for k, v in values.items()]
    if with_write:
        lines.append("conf write")
    return "\n".join(lines) + "\n"


def strip_device_specific(values: "OrderedDict[str, str]") -> "OrderedDict[str, str]":
    return OrderedDict(
        (k, v) for k, v in values.items()
        if not any(k == p or k.startswith(p) for p in DEVICE_SPECIFIC_PREFIXES)
    )


def same_value(expected: str, actual: str, rel_tol: float = 1e-4) -> bool:
    """Treat 'nan' == 'nan', '2' == '2.000000', 0.018307 ≈ 0.0183070004 as equal."""
    e, a = expected.strip(), actual.strip()
    if e == a:
        return True
    try:
        fe, fa = float(e), float(a)
    except ValueError:
        return e.lower() == a.lower()
    if math.isnan(fe) and math.isnan(fa):
        return True
    return math.isclose(fe, fa, rel_tol=rel_tol, abs_tol=1e-9)


def diff(expected: "OrderedDict[str, str]", actual: dict) -> list[tuple[str, str, str | None]]:
    """List of (key, expected, actual). actual None means the device has no such key."""
    out = []
    for k, v in expected.items():
        a = actual.get(k)
        if a is None or not same_value(v, a):
            out.append((k, v, a))
    return out
