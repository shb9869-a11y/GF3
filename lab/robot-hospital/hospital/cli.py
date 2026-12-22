"""hospital — Robot Hospital 2.0 command-line tool."""
from __future__ import annotations

import argparse
import asyncio
import json
import sys
import urllib.error
from pathlib import Path

from . import cfg, firmware as fwmod, ops, xbee
from .link import LinkError, RealLink, SimLink
from .profiles import load_all, load_robots, motor_plan
from .registry import Registry

HERE = Path(__file__).resolve().parent.parent


def parse_ids(text: str) -> list[int]:
    ids = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            ids.extend(range(int(a), int(b) + 1))
        elif part.strip():
            ids.append(int(part))
    return ids


def transport_argv(a) -> list[str]:
    argv = []
    for opt in ("fdcanusb", "can_chan", "can_iface", "force_transport"):
        v = getattr(a, opt, None)
        if v:
            argv += [f"--{opt.replace('_', '-')}", v]
    if getattr(a, "can_disable_brs", False):
        argv.append("--can-disable-brs")
    return argv


def make_link(a, can_id: int):
    if a.sim:
        return SimLink(can_id=can_id, voltage=a.sim_voltage, fault=a.sim_fault)
    return RealLink(can_id, transport_argv(a))


def sim_resolver():
    def resolve(spec):
        return fwmod.Firmware(path=Path("sim-latest.elf"), name="20261109-moteus-sim.elf",
                              tag="firmware v1.2.0 (sim)", version=SimLink.LATEST)
    return resolve


# ---------------------------------------------------------------------------
def cmd_profiles(a, profs, reg):
    for name, p in profs.items():
        miss = p.missing_files()
        print(f"■ {name}  {'(⚠️ layer files missing: ' + ', '.join(m.name for m in miss) + ')' if miss else ''}")
        print(f"   {p.description} / {p.controller} / firmware {p.firmware or 'not set'}")
        print(f"   common: {', '.join(p.common_layers)}   individual: {', '.join(p.layers) or '-'}")
        print(f"   --layer options: {', '.join(p.options) or '-'}\n")


def cmd_show(a, profs, reg):
    p = profs[a.profile]
    notes: list[str] = []
    values = p.full_values(a.layer, fwmod.parse_version(a.firmware), notes)
    for n in notes:
        sys.stdout.write(f"# converted: {n}\n")
    sys.stdout.write(cfg.render(values))


def choose_profile(plan: dict, profs: dict, yes: bool = False, ask=input) -> str:
    """If the map has choices (e.g. C1 4108 / 5008), let the user pick. With --yes, the map default."""
    choices = plan.get("choices") or []
    if not choices or yes:
        return plan["profile"]
    print(f"   This position can take more than one motor type:")
    for i, name in enumerate(choices, 1):
        mark = " (default)" if name == plan["profile"] else ""
        print(f"     {i}) {name} — {profs[name].description if name in profs else ''}{mark}")
    while True:
        try:
            ans = ask("   Pick a number (Enter = default): ").strip()
        except EOFError:
            ans = ""
        if not ans:
            return plan["profile"]
        if ans.isdigit() and 1 <= int(ans) <= len(choices):
            return choices[int(ans) - 1]
        for name in choices:                       # part of the name such as '5008' also works
            if ans in name:
                return name
        print("   Please try again.")


async def cmd_setup(a, profs, reg):
    fields = {k: getattr(a, k) for k in ("kind", "controller", "project", "notes") if getattr(a, k, None)}
    if a.motor_model:
        fields["motor"] = a.motor_model
    if a.robot_map:
        if a.motor is None:
            print("❌ --robot needs a --motor number")
            return 2
        plan = motor_plan(load_robots(a.profiles), a.robot_map, a.motor)
        profile = a.profile or choose_profile(plan, profs, a.yes)
        layers, can_id = plan["layers"] + a.layer, a.id or plan["can_id"]
        fields["robot"] = a.where or plan["robot_label"]
        print(f"🗺️  {plan['robot_label']} → id {can_id}, {profile} + {layers}")
        if plan.get("check"):
            print(f"   ⚠️  map note: {plan['check']}")
    else:
        if a.id is None or not a.profile:
            print("❌ use --robot/--motor, or give --id and --profile together")
            return 2
        profile, layers, can_id = a.profile, a.layer, a.id
        if a.where:
            fields["robot"] = a.where
    p = profs[profile]
    tag = a.tag if a.tag != "auto" else reg.next_tag(a.tag_prefix)
    link = make_link(a, can_id)
    rep = await ops.setup(link, reg, p, layers, tag, flash=a.flash, keep_firmware=a.keep_firmware,
                          online=not a.offline, fw_resolver=sim_resolver() if a.sim else None,
                          factory_reset=a.factory_reset,
                          calibrate=not a.no_calibrate, zero=a.zero, move=not a.no_move,
                          yes=a.yes, force=a.force, device_fields=fields)
    return 0 if rep.ok else 1


async def cmd_verify(a, profs, reg):
    if a.tag:
        dev = reg.get(a.tag)
        if not dev:
            print(f"tag not in the registry: {a.tag}")
            return 2
        p, layers, can_id = profs[dev["profile"]], dev.get("layers") or [], a.id or dev.get("can_id")
    else:
        p, layers, can_id = profs[a.profile], a.layer, a.id
    link = make_link(a, can_id)
    cur = fwmod.parse_version((await link.status()).get("firmware"))
    d = await ops.verify(link, p.full_values(layers, cur))
    if d:
        print(f"❌ {len(d)} mismatch(es) ({p.name} {layers})")
        for k, e, v in d:
            print(f"   {k}: expected {e} / actual {v}")
        return 1
    print(f"✅ all {len(p.full_values(layers))} values match ({p.name} {layers})")
    return 0


async def cmd_diag(a, profs, reg):
    tags = {d.get("can_id"): d["tag"] for d in reg.all() if a.project and d.get("project") == a.project}
    robots = load_robots(a.profiles)
    if a.robot_map:
        ids = parse_ids(a.ids) if a.ids else sorted(robots[a.robot_map]["motors"])
    elif a.ids:
        ids = parse_ids(a.ids)
    else:
        print("❌ --ids or --robot is required")
        return 2
    worst = 0
    for can_id in ids:
        link = make_link(a, can_id)
        tag = a.tag or tags.get(can_id)
        label = ""
        if a.robot_map:
            plan = motor_plan(robots, a.robot_map, can_id)
            label = f" {plan['robot_label']}"
        print(f"── id {can_id}{label}" + (f" ({tag})" if tag else ""))
        results = await ops.diag(link, a.min_voltage, reg, tag, profs)
        if a.robot_map and not tag:
            prof = profs[plan["profile"]]
            if not prof.missing_files(plan["layers"]):
                cur = fwmod.parse_version((await link.status()).get("firmware"))
                d = await ops.verify(link, prof.full_values(plan["layers"], cur))
                results.append(("warn", f"{len(d)} setting(s) differ from the map: " + ", ".join(
                    f"{k}={v}(expected {e})" for k, e, v in d[:5]) + (" …" if len(d) > 5 else ""))
                    if d else ("ok", f"matches the map ({plan['profile']} {plan['layers']})"))
            else:
                results.append(("warn", f"{plan['profile']} layer files missing, settings comparison skipped"))
        for result, note in results:
            icon = {"info": "ℹ️ ", "ok": "✅", "warn": "⚠️ ", "fail": "❌"}[result]
            print(f"   {icon} {note}")
            worst = max(worst, {"info": 0, "ok": 0, "warn": 1, "fail": 2}[result])
        if tag:
            reg.log(tag, "diag", can_id=can_id)
    return worst


async def cmd_backup(a, profs, reg):
    link = make_link(a, a.id)
    path = await ops.backup(link, reg, a.tag, a.label)
    reg.log(a.tag, "backup", path=path, can_id=a.id)
    print(f"✅ backup: {path}\n   to restore: hospital restore --id {a.id} --tag {a.tag} --file {path}")
    return 0


async def cmd_restore(a, profs, reg):
    link = make_link(a, a.id)
    if not ops.ask(f"Restore {a.file} to id {a.id} (including calibration values). Is this a backup of the same motor?", a.yes):
        return 1
    await ops.backup(link, reg, a.tag, "before-restore")
    rc = link.tool("--restore-config", a.file)
    reg.log(a.tag, "restore", file=a.file, rc=rc)
    return rc


async def cmd_fixid(a, profs, reg):
    """Find one motor on the bus and change its id to the wanted number (e.g. left on id 1 after a factory reset)."""
    link = make_link(a, a.id)
    try:
        msg = await ops.find_and_fix_id(link, a.id)
    except ops.Abort as e:
        print(f"❌ {e}")
        return 1
    print(f"✅ {msg or f'id {a.id} already answers — nothing to change'}")
    return 0


async def cmd_zero(a, profs, reg):
    link = make_link(a, a.id)
    if not ops.ask("Is the joint in its zero pose?", a.yes):
        return 1
    off = await ops.zero_external(link)
    reg.log(a.tag, "zero", offset=off, can_id=a.id)
    print(f"✅ motor_position.sources.1.offset = {off} saved")
    return 0


def cmd_devices(a, profs, reg):
    if a.action == "list":
        rows = [d for d in reg.all()
                if (not a.project or d.get("project") == a.project)
                and (not a.status or d.get("status") == a.status)]
        print(f"{'tag':<10}{'status':<8}{'id':>4}  {'profile':<14}{'robot/place':<22}{'project':<18}firmware")
        for d in rows:
            print(f"{d['tag']:<10}{d.get('status',''):<8}{str(d.get('can_id','')):>4}  {d.get('profile',''):<14}"
                  f"{str(d.get('robot','')):<22}{str(d.get('project','')):<18}{d.get('firmware') or ''}")
        print(f"\n{len(rows)} device(s) in total")
    elif a.action == "show":
        d = reg.get(a.tag)
        print(json.dumps(d, ensure_ascii=False, indent=2))
        for h in reg.history(a.tag)[-a.last:]:
            ok = h.get("ok")
            print(f"  {h['time']}  {h['event']:<8} {h.get('who','')}"
                  + ("" if ok is None else ("  ✅" if ok else "  ❌")))
    elif a.action == "set":
        fields = {}
        for kv in a.fields:
            k, v = kv.split("=", 1)
            fields[k] = int(v) if k == "can_id" else v
        d = reg.upsert(a.tag, **fields)
        reg.log(a.tag, "edit", **fields)
        print(json.dumps(d, ensure_ascii=False, indent=2))
    return 0


def cmd_map(a, profs, reg):
    robots = load_robots(a.profiles)
    r = robots[a.robot_name]
    print(f"{r.get('name', a.robot_name)} — source: {r.get('source', '')}\n")
    keys = ["motor_position.sources.1.sign", "motor_position.output.sign",
            "motor_position.rotor_to_output_ratio", "servo.pid_position.kp",
            "servo.pid_position.ki", "servo.pid_position.kd", "servo.max_position_slip"]
    short = ["src1.sign", "out.sign", "ratio", "kp", "ki", "kd", "slip"]
    print(f"{'#':>3} {'joint':<20}{'profile':<19}" + "".join(f"{h:>10}" for h in short))
    for n, m in sorted(r["motors"].items()):
        prof = profs[m["profile"]]
        miss = prof.missing_files(m.get("layers") or [])
        if miss:
            v = cfg.merge(*(cfg.load(f) for f in [prof.root / "layers" / x for x in
                         prof.common_layers + prof.layers + prof.option_files(m.get("layers") or [])]
                         if f.exists()))
        else:
            v = prof.full_values(m.get("layers") or [])
        def short_num(x):
            try:
                return f"{float(x):.6g}"
            except (TypeError, ValueError):
                return str(x)
        row = "".join(f"{short_num(v.get(k, '-')):>10}" for k in keys)
        flag = " ⚠️" if (miss or m.get("check")) else ""
        print(f"{n:>3} {m.get('joint',''):<20}{m['profile']:<19}{row}{flag}")
    print("\n⚠️ = layer files missing (only some values shown) or a note to check")
    return 0


def cmd_firmware(a, profs, reg):
    if a.action == "update":
        fw = fwmod.download(fwmod.latest_release(a.board))
        print(f"✅ latest {fw.tag}: {fw.name} = {fw.version_hex}\n   {fw.path}")
    elif a.action == "releases":
        for r in fwmod.list_releases():
            names = ", ".join(x.get("name", "") for x in (r.get("assets") or [])) or "no attachments"
            print(f"   {r['tag_name']:<22}{(r.get('published_at') or '')[:10]}  {names}")
    elif a.action == "list":
        latest = fwmod.known_latest_version()
        print(f"latest version last seen: {fwmod.fmt(latest)}")
        for pth in fwmod.local_candidates():
            print(f"   {pth}  {fwmod.fmt(fwmod.elf_version(pth))}")
    elif a.action == "info":
        print(f"{a.file}: {fwmod.fmt(fwmod.elf_version(Path(a.file)))}")
    return 0


def cmd_xbee(a, profs, reg):
    baud, values = xbee.inspect(a.port, a.baud)
    if baud is None:
        print("❌ could not enter command mode — check port, power, API/transparent mode, baud rate")
        return 2
    print(f"✅ {a.port} @ {baud} bps")
    for k, v in values.items():
        extra = f" ({xbee.BAUD_INDEX.get(v, '?')} bps)" if k == "BD" else ""
        print(f"   AT{k:<3} {xbee.LABELS[k]:<14} {v}{extra}")
    expect = dict(kv.split("=", 1) for kv in a.expect)
    problems = xbee.check(values, expect)
    for p in problems:
        print(f"   ❌ {p}")
    return 1 if problems else 0


# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="hospital", description="Robot Hospital 2.0 — actuator setup, verification, diagnostics")
    ap.add_argument("--sim", action="store_true", help="practise with a virtual motor, no hardware")
    ap.add_argument("--sim-voltage", type=float, default=24.1, help=argparse.SUPPRESS)
    ap.add_argument("--sim-fault", type=int, default=0, help=argparse.SUPPRESS)
    ap.add_argument("--registry", type=Path, default=HERE / "registry")
    ap.add_argument("--profiles", type=Path, default=HERE / "profiles")
    t = ap.add_argument_group("CAN connection (same options as moteus_tool)")
    t.add_argument("--fdcanusb")
    t.add_argument("--can-chan")
    t.add_argument("--can-iface")
    t.add_argument("--force-transport", choices=["fdcanusb", "pythoncan"])
    t.add_argument("--can-disable-brs", action="store_true")

    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("profiles", help="list profiles and optional layers")

    s = sub.add_parser("show-profile", help="print the merged settings as a cfg")
    s.add_argument("profile")
    s.add_argument("--firmware", help="print converted for this firmware version (e.g. 0x010c or 268)")
    s.add_argument("--layer", action="append", default=[])

    s = sub.add_parser("setup", help="one-click setup: backup→latest firmware→common→calibrate→individual→verify→drive→record")
    s.add_argument("--robot", dest="robot_map", help="robot in robots.yaml (e.g. gf3)")
    s.add_argument("--motor", type=int, help="motor number (with --robot; also used as the CAN id)")
    s.add_argument("--id", type=int, help="CAN id")
    s.add_argument("--profile")
    s.add_argument("--layer", action="append", default=[], help="optional layer (can repeat)")
    s.add_argument("--tag", default="auto", help="tag number. auto = issue a new one")
    s.add_argument("--tag-prefix", default="ACT")
    s.add_argument("--flash", help="'latest' or a .elf path (uploads regardless of version)")
    s.add_argument("--keep-firmware", action="store_true", help="exception to the latest-firmware rule: keep the current version")
    s.add_argument("--offline", action="store_true", help="use the .elf from cache/Downloads without checking GitHub")
    s.add_argument("--factory-reset", action="store_true", help="start with a conf default reset")
    s.add_argument("--zero", action="store_true", help="save the external encoder zero (joint in its zero pose)")
    s.add_argument("--no-calibrate", action="store_true")
    s.add_argument("--no-move", action="store_true")
    s.add_argument("--force", action="store_true", help="continue even if the device rejects some keys")
    s.add_argument("-y", "--yes", action="store_true", help="answer yes to every question")
    s.add_argument("--where", help="place to record in the registry (e.g. 'Aha 5 left foot'). Automatic with --robot")
    s.add_argument("--motor-model", help="motor model (e.g. MJ5208)")
    for f in ("kind", "controller", "project", "notes"):
        s.add_argument(f"--{f}")

    s = sub.add_parser("verify", help="compare device settings with the profile/registry (read only)")
    s.add_argument("--id", type=int)
    s.add_argument("--tag")
    s.add_argument("--profile")
    s.add_argument("--layer", action="append", default=[])

    s = sub.add_parser("diag", help="diagnose several motors at once (read only)")
    s.add_argument("--ids", help="e.g. 1-6 or 1,2,5")
    s.add_argument("--robot", dest="robot_map", help="a whole robot from robots.yaml (e.g. gf3) — compares with the map")
    s.add_argument("--min-voltage", type=float, default=22.0)
    s.add_argument("--project", help="find this project's tags in the registry and compare settings too")
    s.add_argument("--tag", help="registry tag when there is one id")

    s = sub.add_parser("backup", help="save a dump of the current settings")
    s.add_argument("--id", type=int, required=True)
    s.add_argument("--tag", required=True)
    s.add_argument("--label", default="manual")

    s = sub.add_parser("restore", help="restore a backup dump (moteus_tool --restore-config)")
    s.add_argument("--id", type=int, required=True)
    s.add_argument("--tag", required=True)
    s.add_argument("--file", required=True)
    s.add_argument("-y", "--yes", action="store_true")

    s = sub.add_parser("fixid", help="with only one motor connected, find its id and change it to --id, then save")
    s.add_argument("--id", type=int, required=True, help="number to set (GF3 motor number)")

    s = sub.add_parser("zero", help="external encoder zero (same as the old zero.sh)")
    s.add_argument("--id", type=int, required=True)
    s.add_argument("--tag", required=True)
    s.add_argument("-y", "--yes", action="store_true")

    s = sub.add_parser("devices", help="device registry")
    s.add_argument("action", choices=["list", "show", "set"])
    s.add_argument("tag", nargs="?")
    s.add_argument("fields", nargs="*", help="set: robot='Aha 5 left foot' status=repair ...")
    s.add_argument("--project")
    s.add_argument("--status")
    s.add_argument("--last", type=int, default=10)

    s = sub.add_parser("map", help="sign / gear ratio / PID table per robot motor number")
    s.add_argument("robot_name")

    s = sub.add_parser("firmware", help="check / download the latest firmware (update / list / info / releases)")
    s.add_argument("action", choices=["update", "list", "info", "releases"])
    s.add_argument("file", nargs="?")
    s.add_argument("--board", help="r4 / c1 (when the release has per-board files)")

    s = sub.add_parser("xbee", help="read XBee settings (AT commands)")
    s.add_argument("--port", required=True)
    s.add_argument("--baud", type=int)
    s.add_argument("--expect", nargs="*", default=[], help="e.g. BD=7 DH=0 DL=0")
    return ap


def main(argv=None) -> int:
    a = build_parser().parse_args(argv)
    profs = load_all(a.profiles)
    reg = Registry(a.registry)
    handler = globals()["cmd_" + a.cmd.replace("-profile", "")]
    try:
        r = handler(a, profs, reg)
        if asyncio.iscoroutine(r):
            r = asyncio.run(r)
        return int(r or 0)
    except (urllib.error.URLError, urllib.error.HTTPError) as e:
        print(f"❌ could not connect to GitHub ({e}).\n"
              "   check internet/proxy, or continue with firmware already downloaded: hospital firmware list / setup --offline")
        return 2
    except (LinkError, KeyError, RuntimeError, FileNotFoundError) as e:
        print(f"❌ {e}")
        return 2
    except KeyboardInterrupt:
        print("\nstopped")
        return 130


if __name__ == "__main__":
    sys.exit(main())
