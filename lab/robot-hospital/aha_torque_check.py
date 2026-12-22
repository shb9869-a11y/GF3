"""Motor strength check: hold the current position, measure current / torque / temperature while you twist it by hand, and report the cause.

Usage (tview closed, moteus-env active):
    python aha_torque_check.py
    python aha_torque_check.py --fdcanusb COM7 --target 1 --seconds 10
"""
import argparse
import asyncio
import math
import time

import moteus

KEYS = ["servo.max_current_A", "servo.max_power_W", "servo.pid_position.kp",
        "servo.pid_position.kd", "motor.Kv", "servo.fet_junction_hot_start",
        "servo.fet_junction_temperature_margin", "servo.fault_temperature",
        "servo.temperature_margin", "motor_position.rotor_to_output_ratio"]


async def main(args):
    qr = moteus.QueryResolution()
    qr.q_current = moteus.F32
    qr.d_current = moteus.F32
    qr.power = moteus.F32
    qr.motor_temperature = moteus.F32
    qr.temperature = moteus.F32
    qr.voltage = moteus.F32
    transport = moteus.Fdcanusb(args.fdcanusb)
    c = moteus.Controller(id=args.target, transport=transport, query_resolution=qr)
    s = moteus.Stream(c)

    conf = {}
    for k in KEYS:
        try:
            conf[k] = (await s.command(f"conf get {k}".encode(), allow_any_response=True)).decode().strip()
        except Exception:
            conf[k] = "?"
    print("── settings")
    for k, v in conf.items():
        print(f"   {k:42} {v}")

    await c.set_stop()
    await asyncio.sleep(0.2)
    r = await c.query()
    hold = r.values[moteus.Register.POSITION]

    print(f"\nHolding the current position. Twist as hard as you can by hand for {args.seconds:.0f} seconds!")
    for i in (3, 2, 1):
        print(f"   {i}...")
        await asyncio.sleep(1.0)
    print("   now!")

    peak = {"q": 0.0, "d": 0.0, "t": 0.0, "p": 0.0, "dev": 0.0}
    tmax = {"fet": -1e9, "mot": -1e9}
    vmin = 1e9
    fault = 0
    limits = set()
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        r = await c.set_position(position=hold, velocity=0.0, maximum_torque=args.max_torque,
                                 watchdog_timeout=math.nan, query=True)
        v = r.values
        f = int(v.get(moteus.Register.FAULT, 0) or 0)
        if f >= 96:          # 96 and above are "limit active" flags, not faults (106 = FET junction temperature limit)
            limits.add(f)
        elif f:
            fault = f
            break
        q = abs(v.get(moteus.Register.Q_CURRENT, 0.0))
        if q > peak["q"]:
            peak["q"] = q
            peak["d"] = abs(v.get(moteus.Register.D_CURRENT, 0.0))
        peak["t"] = max(peak["t"], abs(v.get(moteus.Register.TORQUE, 0.0)))
        peak["p"] = max(peak["p"], abs(v.get(moteus.Register.POWER, 0.0)))
        peak["dev"] = max(peak["dev"], abs(v.get(moteus.Register.POSITION, hold) - hold))
        tmax["fet"] = max(tmax["fet"], v.get(moteus.Register.TEMPERATURE, -1e9))
        tmax["mot"] = max(tmax["mot"], v.get(moteus.Register.MOTOR_TEMPERATURE, -1e9))
        vmin = min(vmin, v.get(moteus.Register.VOLTAGE, 1e9))
        await asyncio.sleep(0.01)
    await c.set_stop()
    try:
        transport.close()
    except Exception:
        pass

    print("\n── measured (peak while twisting)")
    print(f"   current q     {peak['q']:6.1f} A   (d current then {peak['d']:.1f} A)")
    print(f"   torque        {peak['t']:6.2f} Nm")
    print(f"   power         {peak['p']:6.0f} W")
    print(f"   deflection    {peak['dev'] * 360:6.0f} deg")
    print(f"   temp board/motor {tmax['fet']:.0f} / {tmax['mot']:.0f} °C,  min voltage {vmin:.1f} V")
    if fault:
        print(f"   ⚠️ stopped by fault {fault}")
    if limits:
        print(f"   ℹ️ limits hit: {sorted(limits)}  (106 = FET junction temperature limit, 101/102 = current/torque limit)")

    try:
        max_i = float(conf["servo.max_current_A"])
    except ValueError:
        max_i = 33.0
    print("\n── verdict")
    if fault == 42:
        print("   fault 42 (theta invalid) → stopped before measuring. The aux2 UART fix may not be saved:")
        print("   in tview: conf set aux2.uart.mode 0 / conf set aux2.pins.3.mode 0 / conf write")
    elif fault:
        print(f"   stopped by fault {fault} → no measurement. Show this result to Claude.")
    elif 106 in limits:
        print("   FET junction temperature limit (106) is cutting the current → measure again 1 minute after power-on, or servo.fet_junction_hot_start 0")
    elif peak["dev"] * 360 < 5:
        print("   It barely moved. Twist harder or longer.")
    elif peak["q"] >= 0.75 * max_i:
        if peak["d"] > 0.3 * peak["q"]:
            print("   all the current is used but the d current is large → commutation angle problem (calibrate again).")
        else:
            print(f"   using the full current limit ({max_i:.0f} A) → settings are fine, this is the board/motor's maximum.")
    elif peak["p"] >= 0.9 * float(conf.get("servo.max_power_W", "1e9") or 1e9):
        print("   power limit (max_power_W) reached → raising it gives more strength.")
    elif peak["t"] >= 0.9 * args.max_torque:
        print("   commanded torque limit reached → run again with a higher --max-torque.")
    elif tmax["fet"] > 80 or tmax["mot"] > 60:
        print("   strength may be reduced because of high temperature.")
    else:
        print(f"   current stops at {peak['q']:.0f} A (limit {max_i:.0f} A) → something is limiting it. Show this result to Claude.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--fdcanusb", default="COM7")
    ap.add_argument("--target", type=int, default=1)
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--max-torque", type=float, default=5.0)
    asyncio.run(main(ap.parse_args()))
