"""Device registry — one tag number and history per actuator / board.

registry/devices.yaml          current state (may be edited by hand)
registry/history/<tag>.jsonl   event history (appended by the tool, do not edit)
registry/backups/<tag>/...     config backups (dumps)
"""
from __future__ import annotations

import datetime as dt
import getpass
import json
import socket
from pathlib import Path

import yaml

FIELDS = ["tag", "kind", "motor", "controller", "can_id", "profile", "layers",
          "robot", "project", "status", "firmware", "notes"]
STATUSES = ["active", "spare", "repair", "retired"]


def now() -> str:
    return dt.datetime.now().astimezone().isoformat(timespec="seconds")


class Registry:
    def __init__(self, root: Path):
        self.root = Path(root)
        self.devices_path = self.root / "devices.yaml"
        self.history_dir = self.root / "history"
        self.backup_dir = self.root / "backups"
        for d in (self.history_dir, self.backup_dir):
            d.mkdir(parents=True, exist_ok=True)
        if not self.devices_path.exists():
            self.devices_path.write_text("devices: []\n", encoding="utf-8")

    # ---- devices -------------------------------------------------------
    def _load(self) -> list[dict]:
        data = yaml.safe_load(self.devices_path.read_text(encoding="utf-8")) or {}
        return data.get("devices") or []

    def _save(self, devices: list[dict]) -> None:
        devices = sorted(devices, key=lambda d: str(d.get("tag")))
        text = yaml.safe_dump({"devices": devices}, allow_unicode=True, sort_keys=False)
        self.devices_path.write_text(text, encoding="utf-8")

    def all(self) -> list[dict]:
        return self._load()

    def get(self, tag: str) -> dict | None:
        return next((d for d in self._load() if d.get("tag") == tag), None)

    def upsert(self, tag: str, **fields) -> dict:
        devices = self._load()
        dev = next((d for d in devices if d.get("tag") == tag), None)
        if dev is None:
            dev = {"tag": tag, "status": "active"}
            devices.append(dev)
        for k, v in fields.items():
            if k not in FIELDS:
                raise KeyError(f"unknown field: {k}")
            if v is not None:
                dev[k] = v
        if dev.get("status") not in STATUSES:
            raise ValueError(f"status must be one of {STATUSES}")
        self._save(devices)
        return dev

    def next_tag(self, prefix: str = "ACT") -> str:
        # Avoid tags already used in the history and backup folders, not only devices.yaml
        # (a tag that was only backed up but never registered was once handed to another motor)
        used = [str(d.get("tag", "")) for d in self._load()]
        used += [f.stem for f in self.history_dir.glob(f"{prefix}-*.jsonl")]
        used += [d.name for d in self.backup_dir.glob(f"{prefix}-*") if d.is_dir()]
        nums = [int(t.split("-")[-1]) for t in used
                if t.startswith(prefix + "-") and t.split("-")[-1].isdigit()]
        return f"{prefix}-{(max(nums) + 1) if nums else 1:04d}"

    # ---- history -------------------------------------------------------
    def log(self, tag: str, event: str, **data) -> dict:
        rec = {"time": now(), "who": getpass.getuser(), "host": socket.gethostname(),
               "event": event, **data}
        with open(self.history_dir / f"{tag}.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        return rec

    def history(self, tag: str) -> list[dict]:
        p = self.history_dir / f"{tag}.jsonl"
        if not p.exists():
            return []
        return [json.loads(l) for l in p.read_text(encoding="utf-8").splitlines() if l.strip()]

    def backup_path(self, tag: str, label: str) -> Path:
        d = self.backup_dir / tag
        d.mkdir(parents=True, exist_ok=True)
        stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
        return d / f"{stamp}_{label}.cfg"
