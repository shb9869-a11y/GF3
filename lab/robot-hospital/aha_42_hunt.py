"""Aha C1 5008: find why fault 42 (theta invalid) appears with the new firmware + the 5008 conf.

Starts from a motor that runs fine (old firmware + morning settings), changes one thing at a time and spins it briefly each time.
  A. current state
  B. new firmware only (moteus_tool carries the settings over)
  C. B + commutation encoder PLL 1000 (hospital's value after calibration)
  D. C + every value from hospital c1_5008_24v.cfg
  E. exactly hospital's path (conf default → 5008 values → calibration, firmware kept)
C and D are not saved. At the end state B (new firmware + morning settings) is restored and saved.
A settings dump is kept per step as registry/backups/<tag>/hunt_*.cfg.

Usage (in the robot-hospital folder, moteus-env active, motor without load):
    python aha_42_hunt.py ACT-0010
"""
import argparse
import asyncio
import math
import subprocess
import sys
import time
from pathlib import Path

import moteus

sys.path.insert(0, str(Path(__file__).resolve().parent))
from aha_restore import elf_version, find_backup  # noqa: E402

HERE = Path(__file__).resolve().parent
LAYER = HERE / "profiles" / "layers" / "c1_5008_24v.cfg"
NEW_FW = 0x010100


def tool(args, *extra, out=None):
    cmd = [sys.executable, "-m", "moteus.moteus_tool", "--target", str(args.target),
           "--fdcanusb", args.fdcanusb, *extra]
    print("  $ " + " ".join(str(c) for c in cmd))
    if out:
        with open(out, "w", encoding="utf-8") as fp:
            return subprocess.call(cmd, stdout=fp)
    return subprocess.call(cmd)


async def _session(args, fn):
    transport = moteus.Fdcanusb(args.fdcanusb)
    try:
        c = moteus.Controller(id=args.target, transport=transport)
        return await fn(c)
    finally:
        try:
            transport.close()
        except Exception:
            pass


def conf_lines(lines):
    async def run(c):
        s = moteus.Stream(c)
        bad = []
        for line in lines:
            try:
                await s.command(line.encode("latin1"))
            except Exception:
                bad.append(line)
        return bad
    return run


def spin(c_seconds=2.0):
    async def run(c):
        await c.set_stop()
        await asyncio.sleep(0.2)
        t0 = time.time()
        worst = None
        while time.time() - t0 < c_seconds:
            r = await c.set_position(position=math.nan, velocity=0.2, maximum_torque=2.0,
                                     watchdog_timeout=math.nan, query=True)
            mode = r.values.get(moteus.Register.MODE)
            fault = r.values.get(moteus.Register.FAULT)
            if fault:
                worst = (int(mode or 0), int(fault))
                break
            await asyncio.sleep(0.02)
        await c.set_stop()
        return worst
    return run


def run_session(args, fn):
    for attempt in range(3):
        try:
            return asyncio.run(_session(args, fn))
        except Exception as e:
            if attempt == 2:
                raise
            print(f"   (reconnecting: {e})")
            time.sleep(1.5)


def step(args, name, results):
    print(f"\n▶ {name}")
    worst = run_session(args, spin())
    ok = worst is None
    msg = "✅ runs" if ok else f"❌ fault {worst[1]} (mode {worst[0]})"
    print(f"   {msg}")
    results.append((name, msg))
    return ok


def layer_lines():
    out = []
    for raw in LAYER.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if line.startswith("conf set "):
            out.append(line)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tag")
    ap.add_argument("--fdcanusb", default="COM7")
    ap.add_argument("--target", type=int, default=1)
    args = ap.parse_args()

    backup = find_backup(args.tag)
    if not backup:
        sys.exit(f"❌ no backup: registry/backups/{args.tag}")
    dump_dir = backup.parent
    fw_dir = Path.home() / ".cache" / "robot-hospital" / "firmware"
    new_elf = next((p for p in sorted(fw_dir.glob("*.elf"))
                    if "bootloader" not in p.name.lower() and elf_version(p) == NEW_FW), None)
    if not new_elf:
        sys.exit(f"❌ new firmware (0x{NEW_FW:06x}) file not in {fw_dir}")

    print(f"backup: {backup}\nnew firmware: {new_elf}\nThe motor will turn a few times. Make sure it has no load.")
    if input("Continue? [y/N] ").strip().lower() != "y":
        sys.exit("stopped")

    results = []
    if not step(args, "A. current state", results):
        print("   already 42 in the current state → first restore with python aha_restore.py, then run again")
        return
    tool(args, "--dump-config", out=dump_dir / "hunt_A_now.cfg")

    print("\n■ flashing the new firmware (settings kept)")
    if tool(args, "--flash", str(new_elf)) != 0:
        sys.exit("❌ flash failed")
    time.sleep(1.0)
    tool(args, "--dump-config", out=dump_dir / "hunt_B_newfw.cfg")
    b = step(args, "B. new firmware + morning settings", results)

    if b:
        run_session(args, conf_lines(["conf set motor_position.sources.0.pll_filter_hz 1000"]))
        c_ok = step(args, "C. B + PLL 1000", results)

        bad = run_session(args, conf_lines(layer_lines()))
        if bad:
            print("   rejected lines: " + "; ".join(bad))
        run_session(args, conf_lines(["conf set motor_position.sources.0.pll_filter_hz 1000"]))
        tool(args, "--dump-config", out=dump_dir / "hunt_D_layer.cfg")
        d_ok = step(args, "D. C + 5008 conf values", results)

        if c_ok and d_ok:
            print("\n■ exactly hospital's path: conf default → 5008 values → calibration (firmware kept)")
            cmd = [sys.executable, "-m", "hospital", "--fdcanusb", args.fdcanusb, "setup",
                   "--id", str(args.target), "--profile", "c1_5008_24v", "--factory-reset",
                   "--keep-firmware", "--no-move", "-y", "--tag", args.tag, "--where", "Aha"]
            print("  $ " + " ".join(cmd))
            subprocess.call(cmd, cwd=HERE)
            tool(args, "--dump-config", out=dump_dir / "hunt_E_hospital.cfg")
            e_ok = step(args, "E. hospital path (PLL 1000)", results)
            if not e_ok:
                run_session(args, conf_lines(["conf set motor_position.sources.0.pll_filter_hz 200"]))
                step(args, "E2. E + PLL 200", results)

    print("\n■ restoring and saving state B (new firmware + morning settings, new-firmware format)")
    tool(args, "--restore-config", str(dump_dir / "hunt_B_newfw.cfg"))
    step(args, "F. final (new firmware + morning settings)", results)

    print("\n================ results ================")
    for name, msg in results:
        print(f"{name:<32} {msg}")
    print(f"dumps: {dump_dir}\\hunt_*.cfg")


if __name__ == "__main__":
    main()
