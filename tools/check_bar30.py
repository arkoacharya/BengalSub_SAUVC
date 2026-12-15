#!/usr/bin/env python3
"""Bench check for the Bar30 on the Raspberry Pi's I2C. Needs no Pixhawk.
Prints pressure, temperature and depth (relative to the first 2 s) five times a
second. Dip the sensor in water and the depth should follow. Ctrl-C to quit.

    python3 tools/check_bar30.py [--bus 1] [--density 997]
"""
import argparse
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
    a = ap.parse_args()
    try:
        reader = Bar30Reader(Bar30(bus=a.bus, model=a.model)).start()
    except (OSError, RuntimeError) as exc:
        raise SystemExit(f"Bar30 not found on /dev/i2c-{a.bus}: {exc}\n"
                         f"Check wiring, that I2C is enabled (Ubuntu: on by default; Pi OS: sudo raspi-config), "
                         f"and `i2cdetect -y {a.bus}` shows 76.")
    print(f"model in use: MS5837-{reader.sensor.model.upper()}")
    print("zeroing for 2 s: keep the sensor in air or at the surface...")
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
    while True:
        p, t, _ = reader.latest()
        depth = (p - zero) * 100.0 / (a.density * G)
        print(f"{p:8.1f} hPa  {t:5.1f} C  depth {depth:+.3f} m  i2c errors {reader.errors}")
        time.sleep(0.2)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
