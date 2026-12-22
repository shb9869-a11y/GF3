"""Restore an Aha motor: go back to the old firmware (default 0x010000) and restore the backup hospital took right before setup.

Usage (in the robot-hospital folder, with moteus-env active):
    python aha_restore.py ACT-0010
    python aha_restore.py ACT-0009 --fdcanusb COM7 --target 1

Steps
  1. Find the pre-setup backup in registry/backups/<tag>/ (the oldest *_before.cfg).
  2. Find the firmware .elf with the right version in ~/.cache/robot-hospital/firmware or ~/Downloads.
     If none, download it from the GitHub mjbots/moteus firmware releases and check its version.
  3. moteus_tool --flash (only a file whose version matches exactly)
  4. moteus_tool --restore-config <backup>  (includes conf write)
  5. moteus_tool --info to confirm the firmware version
"""
import argparse
import json
import struct
import subprocess
import sys
import urllib.request
from pathlib import Path

import elftools.elf.elffile

HERE = Path(__file__).resolve().parent
CANDIDATE_TAGS = ["firmware/v1.0.0", "firmware/v1.1.2", "firmware/v1.2.0"]


def elf_version(path: Path):
    try:
        with open(path, "rb") as fp:
            elf = elftools.elf.elffile.ELFFile(fp)
            symtab = elf.get_section_by_name(".symtab")
            if not symtab:
                return None
            sym = symtab.get_symbol_by_name("kMoteusFirmwareVersion")
            if not sym:
                return None
            sym = sym[0]
            sec = elf.get_section(sym["st_shndx"])
            off = sym["st_value"] - sec["sh_addr"]
            return struct.unpack("<i", sec.data()[off:off + 4])[0]
    except Exception:
        return None


def is_fw_elf(name: str) -> bool:
    n = name.lower()
    return n.endswith(".elf") and "bootloader" not in n


def find_local_elf(want: int):
    dirs = [Path.home() / ".cache" / "robot-hospital" / "firmware", Path.home() / "Downloads"]
    for d in dirs:
        if not d.is_dir():
            continue
        for p in sorted(d.glob("*.elf")):
            if is_fw_elf(p.name) and elf_version(p) == want:
                return p
    return None


def download_elf(want: int):
    dest_dir = Path.home() / ".cache" / "robot-hospital" / "firmware"
    dest_dir.mkdir(parents=True, exist_ok=True)
    for tag in CANDIDATE_TAGS:
        url = "https://api.github.com/repos/mjbots/moteus/releases/tags/" + tag.replace("/", "%2F")
        print(f"   checking GitHub {tag}...")
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "robot-hospital"})
            rel = json.load(urllib.request.urlopen(req, timeout=20))
        except Exception as e:
            print(f"     skipped ({e})")
            continue
        for asset in rel.get("assets", []):
            if not is_fw_elf(asset["name"]):
                continue
            dest = dest_dir / asset["name"]
            if not dest.exists():
                print(f"     downloading: {asset['name']}")
                req = urllib.request.Request(asset["browser_download_url"],
                                             headers={"User-Agent": "robot-hospital"})
                dest.write_bytes(urllib.request.urlopen(req, timeout=120).read())
            ver = elf_version(dest)
            print(f"     {asset['name']} = 0x{(ver or 0):06x}")
            if ver == want:
                return dest
    return None


def find_backup(tag: str):
    d = HERE / "registry" / "backups" / tag
    files = sorted(d.glob("*_before.cfg"))
    return files[0] if files else None


def tool(args, *extra):
    cmd = [sys.executable, "-m", "moteus.moteus_tool", "--target", str(args.target),
           "--fdcanusb", args.fdcanusb, *extra]
    print("  $ " + " ".join(str(c) for c in cmd))
    return subprocess.call(cmd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tag", help="hospital tag number (e.g. ACT-0010)")
    ap.add_argument("--fdcanusb", default="COM7")
    ap.add_argument("--target", type=int, default=1)
    ap.add_argument("--want", default="0x010000", help="firmware version to go back to")
    ap.add_argument("--elf", help="give the .elf file directly")
    ap.add_argument("-y", "--yes", action="store_true")
    args = ap.parse_args()
    want = int(args.want, 0)

    backup = find_backup(args.tag)
    if not backup:
        sys.exit(f"❌ no backup: registry/backups/{args.tag}/*_before.cfg")
    print(f"✅ backup to restore: {backup}")

    if args.elf:
        elf = Path(args.elf)
        if elf_version(elf) != want:
            sys.exit(f"❌ {elf} is not version 0x{want:06x} (0x{(elf_version(elf) or 0):06x})")
    else:
        elf = find_local_elf(want) or download_elf(want)
    if not elf:
        sys.exit(f"❌ no firmware file with version 0x{want:06x} found. Download it and pass it with --elf.")
    print(f"✅ firmware file: {elf} (0x{want:06x})")

    if not args.yes:
        ans = input(f"\nFlash motor id {args.target} back to this firmware and restore the backup settings. Continue? [y/N] ")
        if ans.strip().lower() != "y":
            sys.exit("stopped")

    print("\n[1/3] flashing the old firmware")
    if tool(args, "--flash", str(elf)) != 0:
        sys.exit("❌ firmware flash failed — power-cycle and run again")

    print("\n[2/3] restoring the backup settings")
    if tool(args, "--restore-config", str(backup)) != 0:
        sys.exit("❌ settings restore failed")

    print("\n[3/3] check")
    tool(args, "--info")
    print(f"\n🏁 done. Try it in tview --fdcanusb {args.fdcanusb} --target {args.target} with d pos nan 0.1 5.")


if __name__ == "__main__":
    main()
