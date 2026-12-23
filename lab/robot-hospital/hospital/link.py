"""The channel for talking to one motor.

RealLink : a real moteus (fdcanusb / pi3hat / socketcan) via the moteus Python library
SimLink  : a virtual motor for practising and testing the tool without hardware (--sim)

flash and calibrate call the official, proven moteus_tool as-is.
Config writes are sent line by line from here instead of moteus_tool --write-config,
and any rejected line counts as a failure. (moteus_tool only prints rejected lines and still succeeds.)
"""
from __future__ import annotations

import argparse
import asyncio
import math
import re
import shlex
import subprocess
import sys


class LinkError(RuntimeError):
    pass


class BaseLink:
    can_id: int

    async def command(self, line: str, timeout: float = 3.0, any_response: bool = False) -> str: ...
    async def status(self) -> dict: ...
    async def move(self, velocity: float, max_torque: float, seconds: float) -> list[dict]: ...
    async def stop(self) -> None: ...
    def tool(self, *args: str) -> int: ...

    async def drain(self) -> int:
        """Flush leftover diagnostic output (nothing to do on the virtual motor)."""
        return 0

    async def retarget(self, can_id: int) -> None:
        """Talk to a motor with another id over the same CAN adapter (e.g. id becomes 1 after conf default)."""
        self.can_id = can_id

    # ---- common operations ------------------------------------------------
    async def conf_get(self, key: str) -> str | None:
        try:
            # conf get returns only one value line without OK (same as moteus_tool)
            out = await self.command(f"conf get {key}", any_response=True)
        except LinkError:
            return None
        val = out.strip().splitlines()[-1].strip() if out.strip() else None
        if val is None or val.startswith("ERR"):
            return None  # key not in this firmware
        return val

    async def conf_enumerate(self) -> dict[str, str]:
        # The full config list is hundreds of lines. Over Windows fdcanusb it can take well over 30 s
        # (2026-12-23: a C1 on firmware 0x010000 needed more than 30 s). A heartbeat line prints every 5 s meanwhile.
        out = await self.command("conf enumerate", timeout=120.0)
        values = {}
        for line in out.splitlines():
            parts = line.strip().split(None, 1)
            if len(parts) == 2:
                values[parts[0]] = parts[1]
        return values

    async def apply(self, values: dict[str, str]) -> list[str]:
        """Send conf set lines and return the rejected ones. Does not save (conf write)."""
        rejected = []
        for k, v in values.items():
            try:
                await self.command(f"conf set {k} {v}")
            except LinkError:
                rejected.append(f"conf set {k} {v}")
        return rejected

    async def conf_write(self) -> None:
        await self.command("conf write", timeout=15.0)

    async def read_external_raw(self) -> int:
        await self.command("tel fmt motor_position 1")
        out = await self.command("tel get motor_position")
        await self.command("tel fmt motor_position 0")
        await self.command("tel stop")
        m = re.search(r"sources\.1\.raw\s+(-?\d+)", out)
        if not m:
            raise LinkError("could not read the external encoder (sources.1.raw) — check the encoder connection")
        return int(m.group(1))


# ---------------------------------------------------------------------------
# moteus_tool can wait forever when CAN traffic is lost (e.g. "Writing config 0%").
# Every call gets a time limit; past it the process is killed and the step fails with a clear message.
TOOL_TIMEOUTS_S = {"--flash": 300, "--calibrate": 240, "--restore-config": 120}
DEFAULT_TOOL_TIMEOUT_S = 180
TIMEOUT_RC = 124


def tool_timeout(args) -> float:
    for flag, sec in TOOL_TIMEOUTS_S.items():
        if flag in args:
            return sec
    return DEFAULT_TOOL_TIMEOUT_S


def run_tool(cmd: list[str], timeout: float) -> int:
    """Run moteus_tool with a time limit. Returns its exit code, or TIMEOUT_RC if it had to be stopped."""
    proc = subprocess.Popen(cmd)
    try:
        return proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
        print(f"\n   ⏱️  moteus_tool did not finish within {timeout:.0f} s and was stopped.\n"
              "      Usually the CAN link dropped. Power-cycle the motor, check that only one motor is connected,\n"
              "      close tview / GF3 Control, and run the same command again.")
        return TIMEOUT_RC


class _Heartbeat:
    """Print 'still waiting' every few seconds while a slow command runs, so it never looks frozen."""

    def __init__(self, label: str, every: float = 5.0):
        self.label, self.every, self.task = label, every, None

    async def _run(self):
        waited = 0.0
        while True:
            await asyncio.sleep(self.every)
            waited += self.every
            print(f"   … still waiting for the motor ({self.label}, {waited:.0f} s)", flush=True)

    async def __aenter__(self):
        self.task = asyncio.ensure_future(self._run())
        return self

    async def __aexit__(self, *exc):
        self.task.cancel()
        try:
            await self.task
        except BaseException:
            pass
        return False


# ---------------------------------------------------------------------------
class RealLink(BaseLink):
    def __init__(self, can_id: int, transport_argv: list[str]):
        import moteus  # lazy import: not needed when only --sim is used
        self.moteus = moteus
        self.can_id = can_id
        self.transport_argv = transport_argv
        p = argparse.ArgumentParser()
        moteus.make_transport_args(p)
        targs = p.parse_args(transport_argv)
        try:
            self.transport = moteus.get_singleton_transport(targs)
        except Exception as e:  # RuntimeError (not found) or SerialException (port busy / access denied)
            raise LinkError("cannot open the CAN adapter — check the fdcanusb USB connection and the port name "
                            "(--fdcanusb COM7 / /dev/ttyACM0).\n   If tview or GF3 Control is open on the same port, "
                            "close it first. To practise only, use --sim\n   (" + str(e)[:160] + ")") from e
        self.controller = moteus.Controller(id=can_id, transport=self.transport)
        self.stream = moteus.Stream(self.controller)
        self._ready = False

    async def _prepare(self):
        if not self._ready:
            await self.stream.write_message(b"tel stop")
            await asyncio.sleep(0.05)
            await self.drain()
            self._ready = True

    async def drain(self, quiet_s: float = 0.5, max_s: float = 5.0) -> int:
        """Read and discard all leftover output on the diagnostic channel.

        If output from an earlier command (e.g. a timed-out conf enumerate) is left over,
        the next command or moteus_tool reads those lines as its answer.
        Reads until no new data arrives for quiet_s. Returns the number of bytes discarded.
        """
        loop = asyncio.get_running_loop()
        start = last = loop.time()
        total = 0
        while loop.time() - last < quiet_s and loop.time() - start < max_s:
            try:
                # with no motor answering (e.g. id changed by conf default) a read never ends, so wait briefly each time
                async with self.stream.lock:
                    data = await asyncio.wait_for(
                        self.stream._read_without_flow_control(self.stream._maxlen), timeout=quiet_s)
            except asyncio.TimeoutError:
                break
            if data:
                total += len(data)
                last = loop.time()
            else:
                await asyncio.sleep(0.01)
        self.stream._read_data = b""
        await self.controller.flush_transport()
        return total

    async def command(self, line: str, timeout: float = 3.0, any_response: bool = False) -> str:
        await self._prepare()
        try:
            coro = asyncio.wait_for(
                self.stream.command(line.encode("latin1"), allow_any_response=any_response),
                timeout=timeout)
            if timeout > 6:
                async with _Heartbeat(line[:30]):
                    out = await coro
            else:
                out = await coro
        except self.moteus.CommandError as e:
            raise LinkError(str(e)) from e
        except asyncio.TimeoutError as e:
            # flush leftovers so they do not mix into the next command
            try:
                await self.drain()
            except Exception:
                pass
            raise LinkError(f"no response (id {self.can_id}): {line}") from e
        return out.decode("latin1")

    async def status(self) -> dict:
        m = self.moteus
        regs = {
            m.Register.MODE: m.INT8,
            m.Register.FAULT: m.INT8,
            m.Register.VOLTAGE: m.F32,
            m.Register.TEMPERATURE: m.F32,
            m.Register.MOTOR_TEMPERATURE: m.F32,
            m.Register.POSITION: m.F32,
            m.Register.FIRMWARE_VERSION: m.INT32,
        }
        try:
            r = await asyncio.wait_for(self.controller.custom_query(regs), timeout=1.0)
        except asyncio.TimeoutError as e:
            raise LinkError(f"id {self.can_id} not responding — check power, CAN wiring, ID, termination") from e
        v = r.values
        fw = v.get(m.Register.FIRMWARE_VERSION)
        return {
            "mode": int(v.get(m.Register.MODE, -1)),
            "fault": int(v.get(m.Register.FAULT, 0)),
            "voltage": float(v.get(m.Register.VOLTAGE, math.nan)),
            "temperature": float(v.get(m.Register.TEMPERATURE, math.nan)),
            "motor_temperature": float(v.get(m.Register.MOTOR_TEMPERATURE, math.nan)),
            "position": float(v.get(m.Register.POSITION, math.nan)),
            "firmware": f"0x{int(fw):04x}" if fw is not None else None,
        }

    async def move(self, velocity: float, max_torque: float, seconds: float) -> list[dict]:
        """Same as tview 'd pos nan <v> <torque>' for the given seconds."""
        samples = []
        loop = asyncio.get_running_loop()
        end = loop.time() + seconds
        while loop.time() < end:
            r = await self.controller.set_position(
                position=math.nan, velocity=velocity, maximum_torque=max_torque, query=True)
            v = r.values
            samples.append({
                "mode": int(v.get(self.moteus.Register.MODE, -1)),
                "fault": int(v.get(self.moteus.Register.FAULT, 0)),
                "position": float(v.get(self.moteus.Register.POSITION, math.nan)),
                "torque": float(v.get(self.moteus.Register.TORQUE, math.nan)),
            })
            await asyncio.sleep(0.02)
        await self.stop()
        return samples

    async def stop(self) -> None:
        await self.controller.set_stop()

    async def conf_enumerate(self) -> dict[str, str]:
        """Read every setting. If the live read does not finish, fall back to moteus_tool --dump-config."""
        try:
            return await BaseLink.conf_enumerate(self)
        except LinkError:
            print("   ↪ live read did not finish — reading the settings with moteus_tool --dump-config instead", flush=True)
        values = self.dump_config_via_tool()
        if not values:
            raise LinkError(f"could not read the settings of id {self.can_id} (live read and moteus_tool both failed) — "
                            "power-cycle the motor and run again")
        return values

    def dump_config_via_tool(self, timeout: float = 180.0) -> dict[str, str]:
        import tempfile
        cmd = [sys.executable, "-m", "moteus.moteus_tool", "--target", str(self.can_id),
               *self.transport_argv, "--dump-config"]
        self.release()
        try:
            with tempfile.TemporaryFile(mode="w+", encoding="utf-8", errors="replace") as out:
                proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)
                try:
                    proc.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    return {}
                out.seek(0)
                values = {}
                for line in out.read().splitlines():
                    parts = line.strip().split(None, 1)
                    if len(parts) == 2 and "." in parts[0]:
                        values[parts[0]] = parts[1]
                return values
        finally:
            self.reopen()

    def release(self) -> None:
        """Close the connection so moteus_tool can open the same fdcanusb port."""
        if self.transport is None:
            return
        try:
            self.transport.close()
        except Exception:
            pass
        import moteus.transport_factory as tf
        tf.GLOBAL_TRANSPORT = None
        self.transport = None

    def reopen(self) -> None:
        if self.transport is not None:
            return
        p = argparse.ArgumentParser()
        self.moteus.make_transport_args(p)
        self.transport = self.moteus.get_singleton_transport(p.parse_args(self.transport_argv))
        self.controller = self.moteus.Controller(id=self.can_id, transport=self.transport)
        self.stream = self.moteus.Stream(self.controller)
        self._ready = False

    async def retarget(self, can_id: int) -> None:
        self.can_id = can_id
        if self.transport is None:
            return
        self.controller = self.moteus.Controller(id=can_id, transport=self.transport)
        self.stream = self.moteus.Stream(self.controller)
        self._ready = False

    def tool(self, *args: str) -> int:
        self.release()
        try:
            return self._tool(*args)
        finally:
            self.reopen()

    def _tool(self, *args: str) -> int:
        cmd = [sys.executable, "-m", "moteus.moteus_tool", "--target", str(self.can_id),
               *self.transport_argv, *args]
        print("  $", " ".join(shlex.quote(c) for c in cmd))
        return run_tool(cmd, tool_timeout(args))


# ---------------------------------------------------------------------------
class SimLink(BaseLink):
    """Virtual moteus. Like the real firmware, values not saved with conf write are lost on power-cycle."""

    LATEST = 0x010d
    REJECT = {"servo.i_gain", "servo.pwm_comp_off", "servo.pwm_comp_mag", "servo.pwm_scale"}

    def __init__(self, can_id: int = 1, firmware: str = "0x010c", voltage: float = 24.1,
                 fault: int = 0, motor_temperature: float = 27.0, broken_encoder: bool = False):
        self.can_id = can_id
        self.firmware = firmware
        self.flash_cfg = {"id.id": str(can_id), "servo.pid_position.kp": "4",
                          "motor_position.sources.1.offset": "0"}
        self.ram = dict(self.flash_cfg)
        self.voltage = voltage
        self.fault = fault
        self.motor_temperature = motor_temperature
        self.broken_encoder = broken_encoder
        self.calibrated = False
        self.position = 0.0
        self.log: list[str] = []
        self.device_id = can_id      # the id the motor actually answers on

    def _check_id(self, line: str = "") -> None:
        if self.can_id != self.device_id:
            raise LinkError(f"no response (id {self.can_id}): {line}")

    async def command(self, line: str, timeout: float = 3.0, any_response: bool = False) -> str:
        self._check_id(line)
        self.log.append(line)
        p = line.split()
        if p[:2] == ["conf", "set"]:
            if p[2] in self.REJECT:
                raise LinkError(f"ERR unknown config {p[2]}")
            self.ram[p[2]] = " ".join(p[3:])
            if p[2] == "id.id" and int(p[3]) != self.device_id:
                # like a real moteus the id changes at once, so the answer does not come back on the old id
                self.device_id = int(p[3])
                raise LinkError(f"no response (id {self.can_id}): {line}")
            return ""
        if p[:2] == ["conf", "get"]:
            if p[2] not in self.ram:
                raise LinkError("ERR unknown")
            return self.ram[p[2]] + "\n"
        if p[:2] == ["conf", "write"]:
            self.flash_cfg = dict(self.ram)
            return ""
        if p[:2] == ["conf", "default"]:
            # real moteus: every value back to default, and the CAN id becomes 1
            self.ram = {"id.id": "1"}
            if self.device_id != 1:
                self.device_id = 1
                raise LinkError(f"no response (id {self.can_id}): {line}")
            return ""
        if p[:2] == ["conf", "enumerate"]:
            return "".join(f"{k} {v}\n" for k, v in sorted(self.ram.items()))
        if p[:2] == ["tel", "get"]:
            if self.broken_encoder:
                return "motor_position.sources.0.raw 12\n"
            return "motor_position.sources.0.raw 12\nmotor_position.sources.1.raw 1834\n"
        if p[0] == "tel":
            return ""
        raise LinkError(f"ERR {line}")

    def power_cycle(self):
        self.ram = dict(self.flash_cfg)
        self.device_id = int(self.ram.get("id.id", self.device_id))

    async def status(self) -> dict:
        if self.can_id != self.device_id:
            raise LinkError(f"id {self.can_id} not responding — check power, CAN wiring, ID, termination")
        return {"mode": 1 if self.fault else 0, "fault": self.fault, "voltage": self.voltage,
                "temperature": 31.5, "motor_temperature": self.motor_temperature,
                "position": self.position, "firmware": self.firmware}

    async def move(self, velocity, max_torque, seconds):
        steps = max(1, int(seconds / 0.02))
        out = []
        for _ in range(steps):
            self.position += velocity * 0.02
            out.append({"mode": 10, "fault": self.fault, "position": self.position, "torque": 0.05})
        return out

    async def stop(self):
        return None

    def tool(self, *args: str) -> int:
        print("  (sim) moteus_tool", " ".join(args))
        if "--flash" in args:
            self.firmware = f"0x{self.LATEST:04x}"
        if "--calibrate" in args:
            self.calibrated = True
            self.ram["motor.poles"] = "14"
        return 0
