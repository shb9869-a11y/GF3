import asyncio
from pathlib import Path

import pytest

from hospital import cfg, ops
from hospital.link import SimLink
from hospital.profiles import load_all
from hospital.registry import Registry

ROOT = Path(__file__).resolve().parent.parent
PROFS = load_all(ROOT / "profiles")


def run(c):
    return asyncio.run(c)


@pytest.fixture(autouse=True)
def no_network_firmware(monkeypatch):
    """Keep the tests from downloading firmware from the real GitHub."""
    from hospital import firmware
    def offline(*a, **k):
        raise RuntimeError("tests are offline")
    monkeypatch.setattr(firmware, "resolve", offline)


@pytest.fixture
def reg(tmp_path):
    return Registry(tmp_path / "registry")


def test_parse_both_formats_and_later_wins():
    v = cfg.parse_lines("conf set a.b 1\n# comment\nc.d nan\nconf set a.b 2\nconf write\n")
    assert list(v.items()) == [("c.d", "nan"), ("a.b", "2")]


def test_same_value_handles_nan_and_float_format():
    assert cfg.same_value("nan", "nan")
    assert cfg.same_value("2", "2.000000")
    assert cfg.same_value("0.018307", "0.0183070004")
    assert not cfg.same_value("-1", "1")


def test_strip_device_specific_removes_id_and_calibration():
    v = cfg.parse_lines("id.id 3\nmotor.poles 14\nmotor_position.sources.1.offset -12\nservo.pid_position.kp 6\n")
    assert list(cfg.strip_device_specific(v)) == ["servo.pid_position.kp"]


def test_all_profiles_resolve_except_known_todo():
    # both C1 profiles were filled in on 2026-12-18, so everything is complete now
    for name, p in PROFS.items():
        assert not p.missing_files(), name
        for opt in p.options:
            p.full_values([opt])


def test_gf3_common_later_timeout_wins():
    v = PROFS["gf3_arm_2024"].full_values(["sgn_dj_l", "elbow"])
    assert v["servo.default_timeout_s"] == "0.1"
    assert v["motor_position.output.sign"] == "-1"


def test_setup_happy_path_records_history(reg):
    link = SimLink(can_id=4)
    rep = run(ops.setup(link, reg, PROFS["small_2023"], ["diff_left"], "ACT-0007", yes=True,
                        device_fields={"robot": "GF3 left arm 4"}))
    assert rep.ok
    assert link.calibrated
    dev = reg.get("ACT-0007")
    assert dev["can_id"] == 4 and dev["layers"] == ["diff_left"] and dev["robot"] == "GF3 left arm 4"
    assert reg.history("ACT-0007")[-1]["ok"] is True
    # values must survive a power-cycle (conf write check)
    link.power_cycle()
    assert run(ops.verify(link, PROFS["small_2023"].full_values(["diff_left"], 0x010c))) == []


def test_rejected_key_aborts_before_conf_write(reg, tmp_path):
    # a key the device does not know, as during the 268 firmware upgrade
    layers = tmp_path / "p" / "layers"
    layers.mkdir(parents=True)
    (layers / "bad.cfg").write_text("conf set servo.pid_position.kp 6\nconf set servo.i_gain 20\n")
    (tmp_path / "p" / "profiles.yaml").write_text("bad:\n  common_layers: [bad.cfg]\n")
    prof = load_all(tmp_path / "p")["bad"]
    link = SimLink()
    rep = run(ops.setup(link, reg, prof, [], "ACT-0100", yes=True))
    assert not rep.ok
    assert "conf write" not in link.log
    assert not link.calibrated


def test_verify_catches_unsaved_config():
    link = SimLink()
    values = PROFS["middle_2026"].full_values()
    run(link.apply(values))           # conf write forgotten
    link.power_cycle()
    d = run(ops.verify(link, values))
    assert len(d) > 30


def test_zero_external_sets_negative_raw():
    link = SimLink()
    assert run(ops.zero_external(link)) == -1834
    assert link.flash_cfg["motor_position.sources.1.offset"] == "-1834"


def test_zero_external_fails_without_encoder():
    from hospital.link import LinkError
    with pytest.raises(LinkError):
        run(ops.zero_external(SimLink(broken_encoder=True)))


def test_diag_flags_low_voltage_fault_and_thermistor():
    res = run(ops.diag(SimLink(voltage=11.8, fault=33, motor_temperature=float("nan")), 22.0))
    kinds = [r for r, _ in res]
    text = " ".join(n for _, n in res)
    assert "fail" in kinds and "33" in text and "11.8V" in text and "thermistor" in text


def test_diag_detects_drift_from_registry(reg):
    link = SimLink(can_id=2)
    run(ops.setup(link, reg, PROFS["middle_2026"], ["v12"], "ACT-0002", yes=True))
    run(link.command("conf set servo.pid_position.kp 20"))   # someone changed it in tview
    res = run(ops.diag(link, 22.0, reg, "ACT-0002", PROFS))
    assert any(r == "warn" and "kp" in n for r, n in res)


def test_next_tag(reg):
    assert reg.next_tag() == "ACT-0001"
    reg.upsert("ACT-0009")
    assert reg.next_tag() == "ACT-0010"


# ---- firmware (latest rule) -------------------------------------------------
from hospital import firmware as fwmod
from hospital.profiles import load_robots, motor_plan

# actual tag names checked with git ls-remote on 2026-12-11
RELEASES = [
    {"tag_name": "python/v1.1.3", "published_at": "2026-11-07T00:00:00Z",
     "assets": [{"name": "moteus-1.1.3.tar.gz", "browser_download_url": "x"}]},
    {"tag_name": "rust/v0.5.5", "published_at": "2026-09-04T00:00:00Z", "assets": []},
    {"tag_name": "cpp/v1.0.0", "published_at": "2026-10-01T00:00:00Z", "assets": []},
    {"tag_name": "firmware/v1.2.1", "published_at": "2026-12-04T00:00:00Z", "prerelease": False,
     "assets": [{"name": "20261204-bootloader-ea491ba2.elf", "browser_download_url": "x"},
                {"name": "20261204-moteus-ea491ba2.elf", "browser_download_url": "https://e/new.elf"},
                {"name": "notes.txt", "browser_download_url": "x"}]},
    {"tag_name": "firmware/v1.2.0", "published_at": "2026-11-09T00:00:00Z",
     "assets": [{"name": "20261109-moteus-7dddb44c.elf", "browser_download_url": "https://e/old.elf"}]},
    {"tag_name": "0.1-20250920", "published_at": "2025-09-20T00:00:00Z",
     "assets": [{"name": "20250920-moteus-eea39053.elf", "browser_download_url": "https://e/263.elf"}]},
]


def test_latest_release_ignores_python_rust_cpp_tags():
    fw = fwmod.latest_release(fetch=lambda url: RELEASES)
    assert fw.tag == "firmware/v1.2.1" and fw.name == "20261204-moteus-ea491ba2.elf"


def test_latest_release_accepts_old_tag_scheme():
    old_only = [r for r in RELEASES if r["tag_name"].startswith("0.1-")]
    assert fwmod.latest_release(fetch=lambda url: old_only).tag == "0.1-20250920"


def test_latest_release_skips_release_candidates():
    rc = [{"tag_name": "firmware/v1.3.0-rc.1", "published_at": "2026-12-20T00:00:00Z",
           "assets": [{"name": "20261220-moteus-rc.elf", "browser_download_url": "x"}]}] + RELEASES
    assert fwmod.latest_release(fetch=lambda url: rc).tag == "firmware/v1.2.1"


def test_latest_release_refuses_wrong_board_rather_than_guessing():
    """In a release with only per-board .elf files, the wrong board's firmware must not be picked."""
    per_board = [{"tag_name": "firmware/v1.3.0", "published_at": "2027-01-01T00:00:00Z",
                  "assets": [{"name": "20270101-moteus-n1.elf", "browser_download_url": "x"},
                             {"name": "20270101-moteus-r5.elf", "browser_download_url": "x"}]}]
    with pytest.raises(RuntimeError, match="c1"):
        fwmod.latest_release("c1", fetch=lambda url: per_board)
    assert fwmod.latest_release("r5", fetch=lambda url: per_board).name.endswith("r5.elf")


def test_pick_asset_prefers_board_specific_then_generic():
    assets = [{"name": "20261109-moteus-r4.elf"}, {"name": "20261109-moteus-c1.elf"}]
    assert fwmod.pick_asset(assets, "c1")["name"].endswith("c1.elf")
    mixed = [{"name": "a-c1.elf"}, {"name": "20261109-moteus-x.elf"}]
    assert fwmod.pick_asset(mixed)["name"] == "20261109-moteus-x.elf"
    assert fwmod.pick_asset(mixed, "r4")["name"] == "20261109-moteus-x.elf"
    assert fwmod.pick_asset([{"name": "notes.txt"}]) is None


def test_pick_asset_never_picks_the_bootloader():
    """Releases include a bootloader .elf too (actual names confirmed on the mjbots Discord)."""
    sha = "c37aeed0e617c2bbb261b592f16ef0d44f491e14"
    assets = [{"name": f"20260121-bootloader-{sha}.elf"}, {"name": f"20260121-moteus-{sha}.elf"}]
    for board in (None, "r4", "c1"):
        got = fwmod.pick_asset(assets, board)
        assert got is not None and "moteus" in got["name"] and "bootloader" not in got["name"], board
    # with only a bootloader, nothing is picked
    assert fwmod.pick_asset([{"name": f"20260121-bootloader-{sha}.elf"}]) is None


def test_latest_release_refuses_a_bootloader_only_release():
    rel = [{"tag_name": "firmware/v9.9.9", "published_at": "2027-06-01T00:00:00Z",
            "assets": [{"name": "20270601-bootloader-abc.elf", "browser_download_url": "x"}]}]
    with pytest.raises(RuntimeError):
        fwmod.latest_release(fetch=lambda url: rel)


def test_pick_asset_does_not_mistake_sha_hex_for_a_board_name():
    """Reading the c1 inside a SHA as a board name would miss the common .elf (real file name format)."""
    generic = [{"name": "20250920-moteus-eea39053c1acec6223da3cbfcef027c4113c3a8.elf"}]
    for board in (None, "r4", "c1"):
        assert fwmod.pick_asset(generic, board) is generic[0], board
    # real board-specific files are still told apart
    assert fwmod.pick_asset([{"name": "20261204-moteus-c1.elf"}], "r4") is None


def test_local_latest_picks_newest_date(tmp_path):
    for n in ["20240520-moteus-f8c5.elf", "20250920-moteus-eea3.elf", "random.elf"]:
        (tmp_path / n).write_bytes(b"")
    assert fwmod.local_candidates([tmp_path])[0].name == "20250920-moteus-eea3.elf"


def _resolver(version):
    return lambda spec: fwmod.Firmware(path=Path("x.elf"), name="x.elf", tag="firmware vX", version=version)


def test_setup_updates_old_firmware_by_policy(reg):
    link = SimLink(firmware="0x0108")
    rep = run(ops.setup(link, reg, PROFS["middle_2026"], [], "ACT-0200", yes=True,
                        fw_resolver=_resolver(SimLink.LATEST)))
    assert rep.ok and link.firmware == f"0x{SimLink.LATEST:04x}"
    assert reg.get("ACT-0200")["firmware"] == f"0x{SimLink.LATEST:04x}"


def test_setup_skips_flash_when_already_latest(reg):
    link = SimLink(firmware=f"0x{SimLink.LATEST:04x}")
    run(ops.setup(link, reg, PROFS["middle_2026"], [], "ACT-0201", yes=True, calibrate=False,
                  fw_resolver=_resolver(SimLink.LATEST)))
    step = next(s for s in reg.history("ACT-0201")[-1]["steps"] if s["step"] == "Firmware")
    assert step["result"] == "ok" and "already latest" in step["note"]


def test_keep_firmware_exception(reg):
    link = SimLink(firmware="0x0107")
    run(ops.setup(link, reg, PROFS["middle_2026"], [], "ACT-0202", yes=True, keep_firmware=True,
                  fw_resolver=_resolver(SimLink.LATEST)))
    assert link.firmware == "0x0107"


def test_offline_failure_does_not_block_setup(reg):
    def boom(spec):
        raise RuntimeError("no network")
    rep = run(ops.setup(SimLink(), reg, PROFS["middle_2026"], [], "ACT-0203", yes=True, fw_resolver=boom))
    assert rep.ok
    step = next(s for s in reg.history("ACT-0203")[-1]["steps"] if s["step"] == "Firmware")
    assert step["result"] == "warn"


def test_diag_warns_old_firmware():
    res = run(ops.diag(SimLink(firmware="0x0108"), 22.0, latest_fw=SimLink.LATEST))
    assert any(r == "warn" and "latest" in n for r, n in res)


# ---- GF3 motor map -----------------------------------------------------------
ROBOTS = load_robots(ROOT / "profiles")
# 2026-07-11 Google Sheet "GF3 motor sign and output ratio"
SHEET = {1: -1, 7: -1, 2: -1, 8: -1, 3: 1, 9: 1, 4: -1, 10: -1, 5: 1, 11: 1, 6: 1, 12: 1}


def _plan_values(n):
    plan = motor_plan(ROBOTS, "gf3", n)
    prof = PROFS[plan["profile"]]
    files = prof.common_layers + prof.layers + prof.option_files(plan["layers"])
    return cfg.merge(*(cfg.load(prof.root / "layers" / f) for f in files
                       if (prof.root / "layers" / f).exists()))


@pytest.mark.parametrize("n", sorted(SHEET))
def test_gf3_sign_matches_sheet(n):
    v = _plan_values(n)
    assert v["motor_position.sources.1.sign"] == str(SHEET[n])
    assert v["motor_position.output.sign"] == str(SHEET[n])
    assert v["motor_position.rotor_to_output_ratio"] == "1"


def test_gf3_neck_signs():
    assert _plan_values(13)["motor_position.sources.1.sign"] == "-1"
    assert _plan_values(14)["motor_position.sources.1.sign"] == "1"


def test_every_gf3_motor_references_known_layers():
    for n in ROBOTS["gf3"]["motors"]:
        plan = motor_plan(ROBOTS, "gf3", n)
        PROFS[plan["profile"]].option_files(plan["layers"])


# ---- key conversion per firmware version ----------------------------------------
from hospital import compat


def test_translate_middle_to_latest():
    v = PROFS["middle_2026"].full_values([], target=0x010200)
    assert "servo.derate_temperature" not in v and v["servo.temperature_margin"] == "20"
    assert v["servo.motor_temperature_margin"] == "20"
    assert v["motor_position.sources.0.pll_filter_hz"] == "4960"
    assert v["motor_position.sources.1.pll_filter_hz"] == "24.8"
    assert v["servo.max_power_W"] == "150"       # 100 × 60000/40000 — same as the 268 upgrade log


def test_translate_noop_for_same_version():
    v = PROFS["middle_2026"].full_values([], target=0x0107)
    assert v["servo.derate_temperature"] == "50"


def test_neck_layer_uses_its_own_header_version():
    notes = []
    v = PROFS["gf3_neck_2025"].full_values(["sign_neg"], target=0x010200, notes=notes)
    # the 2024 common values are for 0x0107 → pll ×2.48; the neck layer is for 0x010c → pll already in new units
    assert v["motor_position.sources.1.pll_filter_hz"] == "248"
    assert "servo.max_current_desired_rate" in v and "servo.pid_dq.max_desired_rate" not in v
    assert any("gf3_neck_2025.cfg" in n for n in notes)


def test_setup_on_latest_firmware_verifies_translated_keys(reg):
    link = SimLink(firmware=f"0x{0x010200:06x}")
    link.REJECT = SimLink.REJECT | {"servo.derate_temperature", "servo.motor_derate_temperature"}
    rep = run(ops.setup(link, reg, PROFS["middle_2026"], ["sign_pos"], "ACT-0300", yes=True,
                        keep_firmware=True))
    assert rep.ok
    assert link.flash_cfg["servo.temperature_margin"] == "20"


def test_fmt_shows_decimal_studio_numbers():
    assert fwmod.fmt(0x010c) == "0x010c (268)"
    assert fwmod.fmt("0x0107") == "0x0107 (263)"


# ---- added 2026-12-18 -------------------------------------------------------
def test_factory_reset_keeps_non_one_id(reg):
    """Even when conf default sets the id to 1, setup must reconnect at the original id and finish."""
    link = SimLink(can_id=5)
    rep = run(ops.setup(link, reg, PROFS["middle_2026"], ["sign_pos"], "ACT-0500",
                        factory_reset=True, yes=True))
    assert rep.ok, rep
    assert link.can_id == 5 and link.device_id == 5
    link.power_cycle()
    assert link.device_id == 5 and link.flash_cfg["id.id"] == "5"


def test_factory_reset_id_one(reg):
    link = SimLink(can_id=1)
    rep = run(ops.setup(link, reg, PROFS["middle_2026"], [], "ACT-0501", factory_reset=True, yes=True))
    assert rep.ok
    link.power_cycle()
    assert link.device_id == 1


def test_c1_profiles_filled_and_not_converted():
    for name in ("small_c1_4108_24v", "c1_5008_24v"):
        p = PROFS[name]
        assert p.missing_files(["sign_neg", "ratio_direct"]) == []
        notes = []
        v = p.full_values(["sign_neg", "ratio_direct"], 0x010100, notes)
        # written for 0x010e, so power stays the same. PLL and current are the 2026-12-22 fixed values
        assert v["motor_position.sources.0.pll_filter_hz"] == "1000"
        assert v["servo.max_power_W"] == "100"
        assert v["servo.max_current_A"] == "33.25"
        # turn off the UART that conf default in the new firmware puts on aux2 (prevents fault 42)
        assert v["aux2.uart.mode"] == "0"
        assert v["aux2.pins.3.mode"] == "0"
        assert v["motor_position.sources.1.aux_number"] == "2"
        assert notes == []
    assert PROFS["small_c1_4108_24v"].full_values()["servo.pid_position.kp"] == "12"
    assert PROFS["c1_5008_24v"].full_values()["servo.pid_position.kp"] == "10"


def test_gf3_c1_motor_choice():
    from hospital.cli import choose_profile
    from hospital.profiles import load_robots, motor_plan
    plan = motor_plan(load_robots(ROOT / "profiles"), "gf3", 4)
    assert plan["choices"] == ["small_c1_4108_24v", "c1_5008_24v"]
    assert choose_profile(plan, PROFS, ask=lambda _: "") == "small_c1_4108_24v"
    assert choose_profile(plan, PROFS, ask=lambda _: "2") == "c1_5008_24v"
    assert choose_profile(plan, PROFS, ask=lambda _: "5008") == "c1_5008_24v"
    assert choose_profile(plan, PROFS, yes=True) == "small_c1_4108_24v"
    assert motor_plan(load_robots(ROOT / "profiles"), "gf3", 1)["choices"] == []


def test_calibrate_without_external_encoder(reg):
    """During calibration the external encoder settings are switched off, then set back to the profile values."""
    link = SimLink(can_id=8)
    seen = {}
    orig_tool = link.tool
    def tool(*args):
        if "--calibrate" in args:
            seen.update({k: link.ram.get(k) for k in ("motor_position.sources.1.type",
                         "motor_position.output.reference_source", "aux2.i2c.devices.0.type")})
        return orig_tool(*args)
    link.tool = tool
    rep = run(ops.setup(link, reg, PROFS["middle_2026"], ["sign_neg", "lownoise"], "ACT-0800",
                        factory_reset=True, yes=True))
    assert rep.ok, rep
    assert seen == {"motor_position.sources.1.type": "0",
                    "motor_position.output.reference_source": "-1",
                    "aux2.i2c.devices.0.type": "0"}
    link.power_cycle()
    assert link.ram["motor_position.sources.1.type"] == "7"
    assert link.ram["motor_position.output.reference_source"] == "1"
    assert link.ram["aux2.i2c.devices.0.type"] == "2"


def test_next_tag_skips_tags_used_only_in_backups(reg):
    (reg.backup_dir / "ACT-0009").mkdir(parents=True)
    (reg.history_dir / "ACT-0012.jsonl").write_text("", encoding="utf-8")
    assert reg.next_tag() == "ACT-0013"


# ---- 2026-12-22: motor left on another id (id 1 after a factory reset, interrupted setup) ----------------
def test_setup_finds_motor_left_at_id1(reg):
    link = SimLink(can_id=7)
    link.device_id = 1                      # the previous setup was interrupted right after conf default, left on id 1
    link.ram["id.id"] = link.flash_cfg["id.id"] = "1"
    rep = run(ops.setup(link, reg, PROFS["middle_2026"], [], "ACT-0007", yes=True,
                        factory_reset=True, online=False, keep_firmware=True))
    assert link.device_id == 7 and link.flash_cfg["id.id"] == "7"
    assert any(step == "ID recovered" for step, _, _ in rep.steps)
    link.power_cycle()
    assert link.device_id == 7


def test_find_and_fix_id_other_number():
    link = SimLink(can_id=10)
    link.device_id = 4                      # a motor left on its old number (4)
    msg = run(ops.find_and_fix_id(link, 10, scan=range(1, 15)))
    assert "id 4" in msg and link.device_id == 10 and link.flash_cfg["id.id"] == "10"


def test_find_and_fix_id_refuses_two_motors():
    class TwoMotors(SimLink):
        async def command(self, line, timeout=3.0, any_response=False):
            if self.can_id in (1, 5) and line.startswith("conf get"):
                return "x\n"
            raise ops.LinkError("no response")
    with pytest.raises(ops.Abort):
        run(ops.find_and_fix_id(TwoMotors(can_id=9), 9, scan=range(1, 8)))


# ---- 2026-12-23: nothing may hang forever ---------------------------------------
def test_tool_timeouts_per_action():
    from hospital import link as L
    assert L.tool_timeout(("--flash", "x.elf")) == 300
    assert L.tool_timeout(("--calibrate", "--cal-bw-hz", "1000")) == 240
    assert L.tool_timeout(("--dump-config",)) == L.DEFAULT_TOOL_TIMEOUT_S


def test_run_tool_stops_a_hung_process(capsys):
    import sys
    from hospital import link as L
    rc = L.run_tool([sys.executable, "-c", "import time; time.sleep(30)"], timeout=0.5)
    assert rc == L.TIMEOUT_RC
    assert "did not finish" in capsys.readouterr().out


def test_heartbeat_prints_while_waiting(capsys):
    import asyncio
    from hospital import link as L

    async def slow():
        async with L._Heartbeat("conf enumerate", every=0.1):
            await asyncio.sleep(0.35)
    run(slow())
    assert "still waiting" in capsys.readouterr().out


def test_conf_enumerate_falls_back_to_moteus_tool(monkeypatch):
    from hospital import link as L
    rl = L.RealLink.__new__(L.RealLink)
    rl.can_id = 6

    async def boom(self):
        raise L.LinkError("no response (id 6): conf enumerate")
    monkeypatch.setattr(L.BaseLink, "conf_enumerate", boom)
    monkeypatch.setattr(L.RealLink, "dump_config_via_tool", lambda self, timeout=180.0: {"id.id": "6"})
    assert run(rl.conf_enumerate()) == {"id.id": "6"}
