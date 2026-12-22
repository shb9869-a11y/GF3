"""moteus firmware — studio rule: always use the latest firmware.

The latest version is taken from GitHub mjbots/moteus releases whose tag starts with 'firmware'.
(python and rust releases share the same repository, so the 'latest' API cannot be used as-is)

Downloaded .elf files are kept in ~/.cache/robot-hospital/firmware/;
on site without internet, the newest .elf in this cache or ~/Downloads is used.
"""
from __future__ import annotations

import json
import os
import re
import urllib.request
from dataclasses import dataclass
from pathlib import Path

API = "https://api.github.com/repos/mjbots/moteus/releases?per_page=30"
# Two firmware release tag formats have been used (checked with git ls-remote, 2026-12)
#   old:     0.1-20250920        (the 263/268 era the studio used)
#   current: firmware/v1.2.1     (from v1.0.0)
# python/v1.1.3, rust/v0.5.5, cpp/v1.0.0 are not firmware and must be filtered out.
FW_TAG_RE = re.compile(r"^(firmware/|0\.1-\d{8}$)", re.I)
PRERELEASE_RE = re.compile(r"(-rc|rc\.|alpha|beta)", re.I)
# A board name is only accepted as a token surrounded by separators. Searching for (r4|c1|...) alone
# mistakes hex digits inside a commit SHA (…4113c1a8…) for a board name and misses the common .elf.
BOARD_RE = re.compile(r"[-_](r4|r5|c1|n1|x1)(?=[-_.]|$)", re.I)
# Releases contain both firmware and bootloader (actual names confirmed on mjbots Discord #ibulltit):
#   20260121-moteus-c37aeed0e617c2bbb261b592f16ef0d44f491e14.elf      ← firmware
#   20260121-bootloader-c37aeed0e617c2bbb261b592f16ef0d44f491e14.elf  ← bootloader
# The bootloader must never be flashed as firmware, so it is always filtered out by name.
FIRMWARE_NAME_RE = re.compile(r"[-_]moteus[-_]", re.I)
NOT_FIRMWARE_RE = re.compile(r"(bootloader|bl[-_]|debug|symbols)", re.I)
CACHE = Path(os.environ.get("HOSPITAL_FW_CACHE", Path.home() / ".cache" / "robot-hospital" / "firmware"))
LOCAL_DIRS = [CACHE, Path.home() / "Downloads"]
DATE_RE = re.compile(r"^(\d{8})-moteus-")


@dataclass
class Firmware:
    path: Path | None
    name: str
    tag: str | None = None
    url: str | None = None
    version: int | None = None     # firmware version inside the ELF (same number as the device register)

    @property
    def version_hex(self) -> str:
        return fmt(self.version)


def fmt(v) -> str:
    if v is None:
        return "?"
    if isinstance(v, str):
        v = parse_version(v)
        if v is None:
            return "?"
    v = int(v)
    # also show the decimal number the studio uses (263, 268 …)
    return f"0x{v:04x} ({v})" if v < 0x10000 else f"0x{v:06x} (v{v >> 16}.{(v >> 8) & 0xff}.{v & 0xff})"


def parse_version(v) -> int | None:
    if v is None:
        return None
    if isinstance(v, int):
        return v
    try:
        return int(str(v), 16) if str(v).lower().startswith("0x") else int(v)
    except ValueError:
        return None


def elf_version(path: Path) -> int | None:
    try:
        from moteus.moteus_tool import _read_elf
        return int(_read_elf(str(path), [".text"]).firmware_version)
    except Exception:
        return None


def pick_asset(assets: list[dict], board: str | None = None) -> dict | None:
    """The right .elf from a release. None if a board is given and neither its file nor a common file exists.

    In releases with per-board .elf files, flashing the wrong board's firmware must be avoided,
    so no guess such as 'the first .elf' is made.
    """
    elfs = [a for a in assets if a.get("name", "").endswith(".elf")
            and not NOT_FIRMWARE_RE.search(a["name"])]
    if not elfs:
        return None
    named = [a for a in elfs if FIRMWARE_NAME_RE.search(a["name"])]
    if named:
        elfs = named
    generic = [a for a in elfs if not BOARD_RE.search(a["name"])]
    if board:
        for a in elfs:
            m = BOARD_RE.search(a["name"])
            if m and m.group(1).lower() == board.lower():
                return a
        return generic[0] if generic else None   # no board file → only the common file is allowed
    if generic:
        return generic[0]
    return elfs[0] if len(elfs) == 1 else None


def _default_fetch(url):
    req = urllib.request.Request(url, headers={"Accept": "application/vnd.github+json",
                                               "User-Agent": "robot-hospital"})
    with urllib.request.urlopen(req, timeout=15) as r:
        return json.loads(r.read().decode())


def list_releases(fetch=None) -> list[dict]:
    """Firmware releases (newest first). Used to check attachment names by eye."""
    releases = (fetch or _default_fetch)(API)
    fw = [r for r in releases if FW_TAG_RE.match(str(r.get("tag_name", "")))]
    fw.sort(key=lambda r: r.get("published_at") or "", reverse=True)
    return fw


def latest_release(board: str | None = None, fetch=None) -> Firmware:
    """Latest firmware release .elf info from GitHub. fetch is injected for tests."""
    releases = (fetch or _default_fetch)(API)
    fw = [r for r in releases
          if FW_TAG_RE.match(str(r.get("tag_name", "")))
          and not PRERELEASE_RE.search(str(r.get("tag_name", "")))
          and not r.get("prerelease") and not r.get("draft")]
    fw.sort(key=lambda r: r.get("published_at") or "", reverse=True)
    if not fw:
        raise RuntimeError("no firmware release found on GitHub "
                           "(the tag format may have changed again — check FW_TAG_RE)")
    skipped = []
    for r in fw:
        a = pick_asset(r.get("assets") or [], board)
        if a:
            return Firmware(path=None, name=a["name"], tag=r["tag_name"], url=a["browser_download_url"])
        names = [x.get("name") for x in (r.get("assets") or [])]
        skipped.append(f"{r['tag_name']}: {', '.join(names) or 'no attachments'}")
    raise RuntimeError(
        (f"no .elf found for board '{board}'. " if board else "no firmware .elf found. ")
        + "release attachments: " + " | ".join(skipped[:3])
        + "\n   → check the file names and fix board in profiles.yaml, or pass the file with --flash")


def download(fw: Firmware, cache: Path = CACHE) -> Firmware:
    cache.mkdir(parents=True, exist_ok=True)
    dest = cache / fw.name
    if not dest.exists():
        tmp = dest.with_suffix(".part")
        urllib.request.urlretrieve(fw.url, tmp)
        tmp.rename(dest)
    fw.path = dest
    fw.version = elf_version(dest)
    (cache / "latest.json").write_text(json.dumps(
        {"name": fw.name, "tag": fw.tag, "version": fw.version}, ensure_ascii=False), encoding="utf-8")
    return fw


def local_candidates(dirs: list[Path] = None) -> list[Path]:
    out = []
    for d in dirs or LOCAL_DIRS:
        if d.exists():
            out.extend(p for p in d.glob("*moteus*.elf") if DATE_RE.match(p.name))
    # newest first by the date (YYYYMMDD) at the start of the file name
    return sorted(set(out), key=lambda p: p.name, reverse=True)


def local_latest(dirs: list[Path] = None) -> Firmware | None:
    c = local_candidates(dirs)
    if not c:
        return None
    meta = {}
    try:
        meta = json.loads((CACHE / "latest.json").read_text(encoding="utf-8"))
    except Exception:
        pass
    tag = meta.get("tag") if meta.get("name") == c[0].name else None
    return Firmware(path=c[0], name=c[0].name, tag=tag, version=elf_version(c[0]))


def resolve(spec: str, board: str | None = None, online: bool = True, fetch=None) -> Firmware:
    """'latest' or a .elf path → Firmware (file ready to use)."""
    if spec != "latest":
        p = Path(spec).expanduser()
        if not p.exists():
            raise FileNotFoundError(f"firmware file not found: {p}")
        return Firmware(path=p, name=p.name, version=elf_version(p))
    err = None
    if online:
        try:
            return download(latest_release(board, fetch))
        except Exception as e:  # offline on site → use the cache
            err = e
    fw = local_latest()
    if fw:
        if err:
            print(f"   ⚠️  online check failed ({err.__class__.__name__}) — using {fw.name} from cache/Downloads")
        return fw
    raise RuntimeError("latest firmware not found — connect to the internet and run 'hospital firmware update' once")


def known_latest_version() -> int | None:
    """The last latest version seen, without network (for diag)."""
    try:
        return parse_version(json.loads((CACHE / "latest.json").read_text(encoding="utf-8")).get("version"))
    except Exception:
        fw = local_latest()
        return fw.version if fw else None
