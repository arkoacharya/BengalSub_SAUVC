#!/usr/bin/env python3
"""Bench check for the Bar30 on the Raspberry Pi's I2C. Needs no Pixhawk.
Prints pressure, temperature and depth (relative to the first 2 s) five times a
second. Dip the sensor in water and the depth should follow. Ctrl-C to quit.

    python3 tools/check_bar30.py [--bus 1] [--density 997]
    python3 tools/check_bar30.py --config     # bus, model and density from config.toml (+ panel values)
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from auv.bar30 import Bar30, Bar30Reader   # noqa: E402

G = 9.80665


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bus", type=int, default=1, help="I2C bus number (/dev/i2c-N); Raspberry Pi = 1")
    ap.add_argument("--model", default="auto", choices=("auto", "30ba", "02ba"),
                    help="MS5837 variant; auto picks the one that reads a surface pressure")
    ap.add_argument("--density", type=float, default=997.0, help="water density kg/m^3")
    ap.add_argument("--config", action="store_true",
                    help="take bus, model and density from config.toml / config.local.toml")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = never)")
    ap.add_argument("--status-file", help="write the latest reading as JSON here (web panel)")
    a = ap.parse_args()
    if a.config:
        from auv.config import load, local_path
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config.toml")
        d = load(path, local_path(path)).depth
        a.bus, a.model, a.density = d.i2c_bus, d.bar30_model, d.water_density
        print(f"from config: bus {a.bus}, model {a.model}, density {a.density}")
    try:
        reader = Bar30Reader(Bar30(bus=a.bus, model=a.model)).start()
    except (OSError, RuntimeError) as exc:
        raise SystemExit(f"Bar30 not found on /dev/i2c-{a.bus}: {exc}\n"
                         f"Check wiring, that I2C is enabled (Ubuntu: on by default; Pi OS: sudo raspi-config), "
                         f"and `i2cdetect -y {a.bus}` shows 76.")
    print(f"model in use: MS5837-{reader.sensor.model.upper()}", flush=True)
    print("zeroing for 2 s: keep the sensor in air or at the surface...", flush=True)
    if a.status_file:
        try:
            with open(a.status_file + ".tmp", "w") as fh:
                json.dump({"phase": "Bar30 check: zeroing", "model": reader.sensor.model}, fh)
            os.replace(a.status_file + ".tmp", a.status_file)
        except OSError as exc:
            print(f"cannot write panel status {a.status_file}: {exc}", flush=True)
    time.sleep(0.3)
    zero, n, last = 0.0, 0, None
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        s = reader.latest()
        if s and s[2] != last:
            last = s[2]; zero += s[0]; n += 1
        time.sleep(0.005)
    if not n:
        raise SystemExit("no samples from the Bar30")
    zero /= n
    print(f"zero {zero:.1f} hPa from {n} samples ({n / 2:.0f} Hz)")
    stop_at = time.monotonic() + a.duration if a.duration > 0 else None
    k = 0
    while stop_at is None or time.monotonic() < stop_at:
        p, t, _ = reader.latest()
        depth = (p - zero) * 100.0 / (a.density * G)
        if a.status_file:
            try:
                tmp = a.status_file + ".tmp"
                with open(tmp, "w") as fh:
                    json.dump({"phase": "Bar30 check", "pressure": round(p, 1), "surface": round(zero, 1),
                               "depth": round(depth, 3), "temp": round(t, 1),
                               "model": reader.sensor.model, "errors": reader.errors}, fh)
                os.replace(tmp, a.status_file)
            except OSError as exc:              # the panel shows nothing, so say why in its console
                if k % 25 == 0:
                    print(f"cannot write panel status {a.status_file}: {exc}", flush=True)
        if not a.status_file or k % 5 == 0:     # once a second when the panel shows it live
            print(f"{p:8.1f} hPa  {t:5.1f} C  depth {depth:+.3f} m  i2c errors {reader.errors}", flush=True)
        k += 1
        time.sleep(0.2)
    print("check finished")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
