"""Read profiles.yaml and combine layers."""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from . import cfg, compat


@dataclass
class Profile:
    name: str
    description: str
    controller: str
    firmware: str | None
    board: str | None
    min_voltage: float
    conf_version: int
    common_layers: list[str]
    layers: list[str]
    options: dict
    calibrate: dict
    zero_external_encoder: bool
    test_move: dict
    root: Path = field(repr=False, default=Path("."))

    def _files(self, names: list[str]) -> list[Path]:
        return [self.root / "layers" / n for n in names]

    def option_files(self, chosen: list[str]) -> list[str]:
        out: list[str] = []
        for name in chosen:
            if name not in self.options:
                raise KeyError(f"'{self.name}' has no layer: {name}  (available: {', '.join(self.options)})")
            v = self.options[name]
            out.extend(v if isinstance(v, list) else [v])
        return out

    def missing_files(self, chosen: list[str] = ()) -> list[Path]:
        names = self.common_layers + self.layers + self.option_files(list(chosen))
        return [p for p in self._files(names) if not p.exists()]

    def _layer(self, name: str, target: int | None, notes: list | None):
        path = self.root / "layers" / name
        text = path.read_text(encoding="utf-8")
        ver = compat.header_version(text) or self.conf_version
        values, n = compat.translate(cfg.parse_lines(text), ver, target)
        if notes is not None:
            notes.extend(f"[{name}] {x}" for x in n)
        return values

    def common_values(self, target: int | None = None, notes: list | None = None) -> "OrderedDict[str, str]":
        return cfg.merge(*(self._layer(n, target, notes) for n in self.common_layers))

    def post_values(self, chosen: list[str] = (), target: int | None = None,
                    notes: list | None = None) -> "OrderedDict[str, str]":
        names = self.layers + self.option_files(list(chosen))
        return cfg.merge(*(self._layer(n, target, notes) for n in names))

    def full_values(self, chosen: list[str] = (), target: int | None = None,
                    notes: list | None = None) -> "OrderedDict[str, str]":
        return cfg.merge(self.common_values(target, notes), self.post_values(chosen, target, notes))


def load_all(root: Path) -> dict[str, Profile]:
    root = Path(root)
    data = yaml.safe_load((root / "profiles.yaml").read_text(encoding="utf-8")) or {}
    out = {}
    for name, p in data.items():
        out[name] = Profile(
            name=name,
            description=p.get("description", ""),
            controller=p.get("controller", ""),
            firmware=p.get("firmware", "latest"),
            board=p.get("board"),
            min_voltage=float(p.get("min_voltage", 0)),
            conf_version=int(str(p.get("conf_version", compat.DEFAULT_CONF_VERSION)), 0),
            common_layers=list(p.get("common_layers") or []),
            layers=list(p.get("layers") or []),
            options=dict(p.get("options") or {}),
            calibrate=dict(p.get("calibrate") or {"bw_hz": 1000}),
            zero_external_encoder=bool(p.get("zero_external_encoder", False)),
            test_move=dict(p.get("test_move") or {"velocity": 0.1, "max_torque": 5, "seconds": 2}),
            root=root,
        )
    return out


def load_robots(root: Path) -> dict:
    p = Path(root) / "robots.yaml"
    if not p.exists():
        return {}
    data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    for r in data.values():
        r["motors"] = {int(k): v for k, v in (r.get("motors") or {}).items()}
    return data


def motor_plan(robots: dict, robot: str, motor: int) -> dict:
    if robot not in robots:
        raise KeyError(f"robot not in robots.yaml: {robot} (available: {', '.join(robots)})")
    m = robots[robot]["motors"].get(motor)
    if m is None:
        raise KeyError(f"{robot} has no motor {motor} (available: {sorted(robots[robot]['motors'])})")
    return {"can_id": motor, "profile": m["profile"], "layers": list(m.get("layers") or []),
            "robot_label": f"{robots[robot].get('name', robot)} motor {motor} {m.get('joint', '')}".strip(),
            "check": m.get("check"), "choices": list(m.get("choices") or [])}
