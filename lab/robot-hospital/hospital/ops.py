"""Setup, verification and diagnostic procedures. Shared by the CLI and the tests."""
from __future__ import annotations

import asyncio
import math
from dataclasses import dataclass, field

from . import cfg, faults, firmware as fwmod
from .link import BaseLink, LinkError
from .profiles import Profile
from .registry import Registry


class Abort(RuntimeError):
    pass


@dataclass
class Report:
    steps: list[tuple[str, str, str]] = field(default_factory=list)  # (step, result, note)
    ok: bool = True

    def add(self, step: str, result: str, note: str = "") -> None:
        icon = {"ok": "✅", "skip": "⏭️ ", "warn": "⚠️ ", "fail": "❌"}[result]
        print(f"{icon} {step}" + (f" — {note}" if note else ""))
        self.steps.append((step, result, note))
        if result == "fail":
            self.ok = False

    def summary(self) -> dict:
        return {"ok": self.ok, "steps": [{"step": s, "result": r, "note": n} for s, r, n in self.steps]}


def begin(step: str, hint: str = "") -> None:
    """Announce a step before it starts, so a long step never looks frozen."""
    print(f"▶ {step}" + (f" ({hint})" if hint else "") + " …", flush=True)


def ask(msg: str, yes: bool) -> bool:
    if yes:
        print(f"   {msg} → auto-approved (--yes)")
        return True
    try:
        return input(f"   {msg} [y/N] ").strip().lower() in ("y", "yes", "ㅇ")
    except EOFError:
        return False


# ---------------------------------------------------------------------------
def check_status(st: dict, min_voltage: float = 0.0) -> list[tuple[str, str]]:
    """Look at a status dict and return a list of (result, note)."""
    out = []
    if st.get("fault"):
        out.append(("fail", "fault " + faults.describe(st["fault"])))
    v = st.get("voltage", math.nan)
    if math.isnan(v):
        out.append(("warn", "could not read the voltage"))
    elif min_voltage and v < min_voltage:
        out.append(("warn", f"voltage {v:.1f}V < minimum {min_voltage:.1f}V — check battery/power (causes faults 33 and 40)"))
    t = st.get("temperature", math.nan)
    if not math.isnan(t) and t > 60:
        out.append(("warn", f"driver temperature {t:.0f}°C"))
    mt = st.get("motor_temperature", math.nan)
    if math.isnan(mt) or mt < -20 or mt > 120:
        out.append(("warn", f"motor thermistor reading looks wrong ({mt}) — check thermistor wiring, servo.motor_thermistor_ohm=47000"))
    elif mt > 50:
        out.append(("warn", f"motor temperature {mt:.0f}°C — overheating risk"))
    if not out:
        out.append(("ok", f"{v:.1f}V, driver {t:.0f}°C, motor {mt:.0f}°C, firmware {st.get('firmware')}"))
    return out


async def backup(link: BaseLink, reg: Registry, tag: str, label: str) -> str:
    values = await link.conf_enumerate()
    path = reg.backup_path(tag, label)
    # dump format that moteus_tool --restore-config can restore directly
    path.write_text("".join(f"{k} {v}\n" for k, v in values.items()), encoding="utf-8")
    return str(path)


async def _firmware_step(link, rep, prof, st, flash, keep_firmware, online, yes, resolver):
    want = flash or (None if keep_firmware else prof.firmware)
    if not want:
        rep.add("Firmware", "skip", "--keep-firmware" if keep_firmware else "no firmware set in the profile")
        return
    resolver = resolver or (lambda spec: fwmod.resolve(spec, board=prof.board, online=online))
    try:
        fw = resolver(want)
    except Exception as e:
        if flash:
            raise Abort(f"could not prepare firmware: {e}")
        rep.add("Firmware", "warn", f"could not check the latest firmware, keeping the current version ({e})")
        return
    cur = fwmod.parse_version(st.get("firmware"))
    label = f"{fw.name}" + (f" [{fw.tag}]" if fw.tag else "") + f" = {fw.version_hex}"
    if not flash and cur is not None and fw.version is not None and cur >= fw.version:
        rep.add("Firmware", "ok", f"already latest {fwmod.fmt(cur)} ({label})")
        return
    if not flash and not ask(f"Update firmware {fwmod.fmt(cur)} → {label}. Continue?", yes):
        rep.add("Firmware", "warn", f"update skipped by user — current {fwmod.fmt(cur)}, latest {fw.version_hex}")
        return
    await link.drain()  # so moteus_tool does not read earlier output as its answer
    begin("Firmware upload", "1–3 min, do not unplug")
    if link.tool("--flash", str(fw.path)) != 0:
        raise Abort("firmware upload failed or timed out — power-cycle the motor and run setup again")
    st2 = await link.status()
    new = fwmod.parse_version(st2.get("firmware"))
    if fw.version is not None and new != fw.version:
        raise Abort(f"version after upload is {fwmod.fmt(new)} — expected {fw.version_hex}")
    rep.add("Firmware", "ok", f"{fwmod.fmt(cur)} → {fwmod.fmt(new)} ({fw.name})")


async def apply_and_write(link: BaseLink, values: dict, force: bool) -> list[str]:
    rejected = await link.apply(values)
    if rejected and not force:
        raise Abort("the device rejected some settings, stopped without saving (keys probably do not match the firmware version):\n  "
                    + "\n  ".join(rejected) + "\n  use --force to ignore and continue")
    await link.conf_write()
    return rejected


async def verify(link: BaseLink, expected: dict) -> list[tuple[str, str, str | None]]:
    actual = {}
    for k in expected:
        actual[k] = await link.conf_get(k)
    return cfg.diff(expected, {k: v for k, v in actual.items() if v is not None})


async def zero_external(link: BaseLink) -> int:
    raw = await link.read_external_raw()
    await link.command(f"conf set motor_position.sources.1.offset {-raw}")
    await link.conf_write()
    return -raw


# ---------------------------------------------------------------------------
# External encoder settings switched off only during calibration: (key, value while off)
EXTERNAL_ENCODER_KEYS = (
    ("motor_position.output.reference_source", "-1"),
    ("motor_position.sources.1.type", "0"),
    ("aux2.i2c.devices.0.type", "0"),
)


async def external_encoder_off(link: BaseLink, expected: dict) -> dict:
    """If the profile has an external encoder, switch its settings off for now. Returns the values to restore (dict)."""
    saved = {}
    for key, off in EXTERNAL_ENCODER_KEYS:
        want = expected.get(key)
        if want is None or want == off:
            continue
        saved[key] = want
    for key, off in EXTERNAL_ENCODER_KEYS:
        if key in saved:
            await link.command(f"conf set {key} {off}")
    return saved


async def external_encoder_restore(link: BaseLink, saved: dict) -> None:
    for key, _ in reversed(EXTERNAL_ENCODER_KEYS):
        if key in saved:
            await link.command(f"conf set {key} {saved[key]}")
    await link.conf_write()


async def _responds(link: BaseLink, can_id: int, timeout: float = 0.4) -> bool:
    await link.retarget(can_id)
    try:
        await link.command("conf get id.id", timeout=timeout, any_response=True)
        return True
    except LinkError:
        return False


async def _set_id(link: BaseLink, have: int, want: int, tries: int = 3) -> None:
    """Change the motor answering on id `have` to id `want` and save."""
    if have != want:
        await link.retarget(have)
        try:
            await link.command(f"conf set id.id {want}", timeout=2.0)
        except LinkError:
            pass  # the id changes at once, so no answer on the old id is normal
    await link.retarget(want)
    last = None
    for _ in range(tries):
        try:
            await link.conf_write()
            return
        except LinkError as e:
            last = e
            await asyncio.sleep(0.3)
    raise LinkError(f"could not save id {want} ({last})")


async def find_and_fix_id(link: BaseLink, want: int, scan=range(1, 33)) -> str | None:
    """When id `want` does not answer, find the motor that answers on the bus and change its id to `want`.

    Fixes motors left on id 1 (or another number) by a factory reset (conf default) or an interrupted setup.
    Only this one motor may be on the bus. Returns a description if fixed, None if `want` already answers.
    """
    if await _responds(link, want, timeout=1.0):
        return None
    order = [1] + [i for i in scan if i not in (1, want)]
    print(f"   🔎 id {want} does not answer — searching the bus for the motor (id {order[0]}~{max(order)})...")
    found = []
    for n, cid in enumerate(order, 1):
        if n % 8 == 1:
            print(f"      checking id {cid}… ({n}/{len(order)})", flush=True)
        if await _responds(link, cid):
            found.append(cid)
            if cid == 1 and len(found) == 1:
                # most common right after a factory reset. Keep checking the rest to make sure only one motor is connected
                continue
    await link.retarget(want)
    if not found:
        raise Abort(f"neither id {want} nor any other id ({order[0]}~{max(order)}) answers — check power, CAN wiring, termination")
    if len(found) > 1:
        raise Abort(f"several motors answered (ids {found}) — connect only the motor to set up and run again")
    have = found[0]
    try:
        await _set_id(link, have, want)
    except LinkError as e:
        raise Abort(f"could not change id {have} → {want}. In tview --target {have}: "
                    f"conf set id.id {want} / conf write ({e})")
    if not await _responds(link, want, timeout=1.0):
        raise Abort(f"changed id {have} → {want} but no answer — power-cycle and run again")
    return f"motor was on id {have} → changed to id {want} and saved"


async def factory_reset_keep_id(link: BaseLink) -> str:
    """After conf default, put the original CAN id back and save.

    moteus switches its CAN id to 1 the moment it gets conf default, so the original id no longer answers.
    → talk to id 1 to set id.id back, return to the original id and conf write.
    If that still fails, scan the bus for the motor and set its id back.
    Only this one motor may be on the bus (another motor on id 1 would get mixed in).
    """
    want = link.can_id
    try:
        await link.command("conf default", timeout=2.0)
    except LinkError:
        pass  # the id changed to 1, so no answer is normal
    await asyncio.sleep(0.2)
    try:
        if want != 1:
            await _set_id(link, 1, want)
        else:
            await link.command("conf set id.id 1")
            await link.conf_write()
    except LinkError:
        fixed = await find_and_fix_id(link, want)
        return f"conf default, {fixed or f'id.id={want}'}"
    return f"conf default, id.id={want} restored and saved"


async def setup(link: BaseLink, reg: Registry, prof: Profile, layers: list[str], tag: str, *,
                flash: str | None = None, keep_firmware: bool = False, online: bool = True,
                factory_reset: bool = False, calibrate: bool = True,
                zero: bool = False, move: bool = True, yes: bool = False, force: bool = False,
                device_fields: dict | None = None, fw_resolver=None) -> Report:
    rep = Report()
    print(f"\n🏥 Robot Hospital — {tag} (CAN id {link.can_id}) / profile {prof.name} + {layers or 'no layers'}\n")

    try:
        # 0. prepare
        missing = prof.missing_files(layers)
        if missing:
            raise Abort("profile layer files missing: " + ", ".join(str(m) for m in missing))
        try:
            st = await link.status()
        except LinkError as e:
            # if the motor was left on another id (1 after a factory reset, etc.), find it and set the id back
            fixed = await find_and_fix_id(link, link.can_id)
            if not fixed:
                raise Abort(str(e))
            rep.add("ID recovered", "ok", fixed)
            try:
                st = await link.status()
            except LinkError as e2:
                raise Abort(str(e2))
        for result, note in check_status(st, prof.min_voltage):
            # faults before setup are common (36 not configured, etc.) → warning only
            rep.add("Pre-check", "warn" if result == "fail" else result, note)

        # 1. backup
        begin("Backup before", "reads every setting, can take 1–2 min on Windows")
        rep.add("Backup before", "ok", await backup(link, reg, tag, "before"))

        # 2. firmware — rule: latest firmware
        await _firmware_step(link, rep, prof, st, flash, keep_firmware, online, yes, fw_resolver)

        # 3. factory reset
        if factory_reset:
            if not ask("conf default will erase all settings (the CAN id is put back). Continue?", yes):
                raise Abort("cancelled by user")
            begin("Factory reset", "a few seconds")
            rep.add("Factory reset", "ok", await factory_reset_keep_id(link))

        # 4. common values — keys converted for the device firmware version
        target = fwmod.parse_version((await link.status()).get("firmware"))
        notes: list[str] = []
        expected = prof.full_values(layers, target, notes)
        if notes:
            rep.add("Firmware conversion", "ok", f"{len(notes)} change(s) for {fwmod.fmt(target)}\n      " + "\n      ".join(notes))
        common = prof.common_values(target)
        rej = await apply_and_write(link, common, force)
        rep.add("Common settings", "warn" if rej else "ok",
                f"{len(common)} values" + (f", {len(rej)} rejected and ignored" if rej else ""))

        # 5. calibration
        if calibrate:
            warn = prof.calibrate.get("warn", "")
            if not ask(f"Calibration — {warn}. Ready?", yes):
                raise Abort("calibration cancelled by user")
            # so calibration works without the external encoder, its settings are switched off only during calibration
            # (calibration only uses the motor's internal encoder. The external encoder is zeroed after mounting on the robot)
            ext_off = await external_encoder_off(link, expected)
            try:
                await link.drain()
                begin("Calibration", "30–90 s, the motor turns")
                ok = link.tool("--calibrate", "--cal-bw-hz", str(prof.calibrate.get("bw_hz", 1000))) == 0
            finally:
                if ext_off:
                    await external_encoder_restore(link, ext_off)
            if not ok:
                raise Abort("calibration failed or timed out — check fault 32 (magnet/encoder) and 33 (power), "
                            "power-cycle and run setup again")
            rep.add("Calibration", "ok", f"bw {prof.calibrate.get('bw_hz', 1000)} Hz"
                    + (" (external encoder off during calibration → back on)" if ext_off else ""))
        else:
            rep.add("Calibration", "skip", "--no-calibrate")

        # 6. individual values
        post = prof.post_values(layers, target)
        if post:
            rej = await apply_and_write(link, post, force)
            rep.add("Individual settings", "warn" if rej else "ok", f"{len(post)} values ({', '.join(layers) or 'default'})")
        else:
            rep.add("Individual settings", "skip", "no individual layers")

        # 7. external encoder zero
        if zero and prof.zero_external_encoder:
            if ask("Is the joint in its zero pose? The current position will be saved as external encoder 0.", yes):
                off = await zero_external(link)
                rep.add("External encoder zero", "ok", f"offset {off}")
            else:
                rep.add("External encoder zero", "skip", "skipped by user")
        else:
            rep.add("External encoder zero", "skip", "no --zero" if prof.zero_external_encoder else "not used by this profile")

        # 8. read-back verification — the core of this job
        begin("Read-back check", "reads every setting, can take 1–2 min on Windows")
        d = await verify(link, expected)
        if d:
            lines = [f"{k}: expected {e} / actual {a}" for k, e, a in d]
            rep.add("Read-back check", "fail", f"{len(d)} mismatch(es)\n      " + "\n      ".join(lines))
        else:
            rep.add("Read-back check", "ok", f"all {len(expected)} values match")

        # 9. status
        st = await link.status()
        for result, note in check_status(st, prof.min_voltage):
            rep.add("Status after", result, note)

        # 10. drive test
        if move and rep.ok:
            tm = prof.test_move
            if ask(f"Drive test: velocity {tm['velocity']} rev/s, max torque {tm['max_torque']}, {tm['seconds']} s. "
                   "Is the area around the motor clear?", yes):
                samples = await link.move(tm["velocity"], tm["max_torque"], tm["seconds"])
                fault = next((s["fault"] for s in samples if s["fault"]), 0)
                travel = samples[-1]["position"] - samples[0]["position"] if samples else 0
                if fault:
                    rep.add("Drive test", "fail", faults.describe(fault))
                elif abs(travel) < abs(tm["velocity"]) * tm["seconds"] * 0.3:
                    rep.add("Drive test", "warn", f"moved {travel:+.3f} rev — less than expected (binding / low torque?)")
                else:
                    rep.add("Drive test", "ok", f"moved {travel:+.3f} rev")
            else:
                rep.add("Drive test", "skip", "skipped by user")
        else:
            rep.add("Drive test", "skip", "--no-move" if not move else "an earlier step failed")

    except Abort as e:
        rep.add("Aborted", "fail", str(e))

    # 11. record
    try:
        st = await link.status()
        fw = st.get("firmware")
    except LinkError:
        fw = None
    if rep.ok:
        try:
            rep.add("Backup after", "ok", await backup(link, reg, tag, "after"))
        except LinkError as e:
            rep.add("Backup after", "warn", str(e))
    fields = dict(device_fields or {})
    fields.update(can_id=link.can_id, profile=prof.name, layers=list(layers), firmware=fw)
    if rep.ok:
        fields.setdefault("status", "active")
    reg.upsert(tag, **fields)
    reg.log(tag, "setup", profile=prof.name, layers=list(layers), can_id=link.can_id, firmware=fw,
            **rep.summary())
    print(f"\n{'🎉 Done' if rep.ok else '🩺 Problems found'} — history: registry/history/{tag}.jsonl\n")
    return rep


async def diag(link: BaseLink, min_voltage: float, reg: Registry | None = None,
               tag: str | None = None, profiles: dict | None = None,
               latest_fw: int | None = None) -> list[tuple[str, str]]:
    try:
        st = await link.status()
    except LinkError as e:
        return [("fail", str(e))]
    out = check_status(st, min_voltage)
    out.insert(0, ("info", f"mode: {faults.MODES.get(st['mode'], st['mode'])}"))
    latest = fwmod.known_latest_version() if latest_fw is None else latest_fw
    cur = fwmod.parse_version(st.get("firmware"))
    if latest is not None and cur is not None and cur < latest:
        out.append(("warn", f"firmware {fwmod.fmt(cur)} < latest {fwmod.fmt(latest)} — run hospital setup or --flash latest"))
    if reg and tag and profiles:
        dev = reg.get(tag)
        if dev and dev.get("profile") in profiles:
            prof = profiles[dev["profile"]]
            if dev.get("firmware") and st.get("firmware") and dev["firmware"] != st["firmware"]:
                out.append(("warn", f"firmware differs from the registry ({dev['firmware']}): {st['firmware']}"))
            d = await verify(link, prof.full_values(dev.get("layers") or [], cur))
            if d:
                out.append(("warn", f"{len(d)} setting(s) differ from the registry: " +
                            ", ".join(f"{k}={a}(expected {e})" for k, e, a in d[:6]) + (" …" if len(d) > 6 else "")))
            else:
                out.append(("ok", f"settings match the registry ({prof.name} {dev.get('layers') or ''})"))
    return out
