"""XBee settings check (AT command mode).

Baud rates 9600 and 115200 have both been used, so several speeds are tried in turn until one answers.
Read only. Nothing is changed (use XCTU to change settings).
"""
from __future__ import annotations

import time

BAUD_INDEX = {"3": 9600, "4": 19200, "5": 38400, "6": 57600, "7": 115200}
QUERIES = ["VR", "HV", "ID", "CH", "CE", "AP", "BD", "SH", "SL", "DH", "DL", "NI"]
LABELS = {"VR": "firmware", "HV": "hardware", "ID": "PAN ID", "CH": "channel", "CE": "coordinator/role",
          "AP": "API mode", "BD": "baud rate", "SH": "address high", "SL": "address low",
          "DH": "dest. high", "DL": "dest. low", "NI": "name"}


def _cmd(ser, text: str, wait: float = 0.3) -> str:
    ser.reset_input_buffer()
    ser.write(text.encode())
    time.sleep(wait)
    return ser.read(ser.in_waiting or 64).decode(errors="replace").strip()


def enter_command_mode(port: str, bauds: list[int]):
    import serial
    for baud in bauds:
        ser = serial.Serial(port, baud, timeout=0.5)
        time.sleep(1.1)                       # guard time
        ser.reset_input_buffer()
        ser.write(b"+++")
        time.sleep(1.2)
        resp = ser.read(ser.in_waiting or 3).decode(errors="replace")
        if "OK" in resp:
            return ser, baud
        ser.close()
    return None, None


def inspect(port: str, baud: int | None = None) -> tuple[int | None, dict]:
    bauds = [baud] if baud else [9600, 115200, 57600, 38400, 19200]
    ser, found = enter_command_mode(port, bauds)
    if ser is None:
        return None, {}
    values = {}
    try:
        for q in QUERIES:
            values[q] = _cmd(ser, f"AT{q}\r")
    finally:
        _cmd(ser, "ATCN\r")
        ser.close()
    return found, values


def check(values: dict, expect: dict) -> list[str]:
    problems = []
    for k, v in expect.items():
        got = values.get(k.upper())
        if got is None or got.upper().lstrip("0") != v.upper().lstrip("0"):
            problems.append(f"AT{k.upper()}: expected {v} / actual {got}")
    return problems
