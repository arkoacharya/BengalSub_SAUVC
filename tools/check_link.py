#!/usr/bin/env python3
"""Bench check. Never arms. Prints heartbeat, mode, attitude, ArduSub's own
depth (VFR_HUD alt, what ALT_HOLD holds) and every SCALED_PRESSURE* message
twice a second, so you can see:
  * that MAVLink works and the autopilot is ArduSub,
  * that ArduSub's depth goes up when the Bar30 goes under water,
  * that heading follows when you rotate the vehicle by hand,
  * which SCALED_PRESSUREn is the Bar30: put the Bar30 ~30 cm under water
    (or press a finger on it) and watch which one rises by ~30 hPa.
Ctrl-C to quit.

    python3 tools/check_link.py [--url /dev/ttyACM0] [--baud 115200]
    python3 tools/check_link.py --find-bar30     # guided test that names the Bar30 message
"""
import argparse
import math
import time

from pymavlink import mavutil


def average_pressures(m, seconds):
    """Average every SCALED_PRESSURE* message over `seconds`, keeping the link alive."""
    mu = mavutil.mavlink
    sums, end, last_hb = {}, time.monotonic() + seconds, 0.0
    while time.monotonic() < end:
        if time.monotonic() - last_hb > 1.0:
            m.mav.heartbeat_send(mu.MAV_TYPE_GCS, mu.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_hb = time.monotonic()
        msg = m.recv_match(type=["SCALED_PRESSURE", "SCALED_PRESSURE2", "SCALED_PRESSURE3"],
                           blocking=True, timeout=0.2)
        if msg is not None:
            tot, n = sums.get(msg.get_type(), (0.0, 0))
            sums[msg.get_type()] = (tot + msg.press_abs, n + 1)
    return {k: tot / n for k, (tot, n) in sums.items() if n}


def find_bar30(m):
    print("Step 1: keep the Bar30 in air (or the vehicle floating with the sensor at the surface).")
    input("Press Enter to measure the baseline...")
    base = average_pressures(m, 3.0)
    if not base:
        raise SystemExit("No SCALED_PRESSURE* messages at all. Is ArduSub sending them?")
    for k, v in sorted(base.items()):
        print(f"  {k}: {v:.1f} hPa")
    print("Step 2: hold the Bar30 ~30 cm under water (or press a fingertip firmly on its port).")
    input("Press Enter while holding it there...")
    after = average_pressures(m, 3.0)
    deltas = {k: after[k] - base[k] for k in base if k in after}
    for k, d in sorted(deltas.items()):
        print(f"  {k}: {d:+.1f} hPa")
    best = max(deltas, key=lambda k: deltas[k])
    others = [d for k, d in deltas.items() if k != best]
    if deltas[best] < 10 or (others and deltas[best] < 3 * max(max(others), 1.0)):
        print("No clear winner. Submerge deeper or press harder and run again.")
        return
    print(f"\nThe Bar30 is {best}. Put this in config.toml under [link]:")
    print(f'  pressure_msg = "{best}"')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--find-bar30", action="store_true",
                    help="compare pressures before/after you submerge the Bar30 and name it")
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.url, baud=a.baud, source_system=255, source_component=191)
    hb = m.wait_heartbeat(timeout=15)
    if hb is None:
        raise SystemExit("No heartbeat. Check the cable, the URL and that nothing else holds the port.")
    sub = hb.type == mavutil.mavlink.MAV_TYPE_SUBMARINE
    print(f"Heartbeat OK: sys {m.target_system} comp {m.target_component}, "
          f"type {hb.type} ({'ArduSub' if sub else 'NOT a submarine: flash ArduSub'})")
    mu = mavutil.mavlink
    for mid in (mu.MAVLINK_MSG_ID_ATTITUDE, mu.MAVLINK_MSG_ID_VFR_HUD, mu.MAVLINK_MSG_ID_SCALED_PRESSURE,
                mu.MAVLINK_MSG_ID_SCALED_PRESSURE2, mu.MAVLINK_MSG_ID_SCALED_PRESSURE3):
        m.mav.command_long_send(m.target_system, m.target_component,
                                mu.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 100_000, 0, 0, 0, 0, 0)

    if a.find_bar30:
        find_bar30(m)
        return

    latest, last_print, last_hb = {}, 0.0, 0.0
    while True:
        msg = m.recv_match(blocking=True, timeout=0.2)
        now = time.monotonic()
        if now - last_hb > 1.0:
            m.mav.heartbeat_send(mu.MAV_TYPE_GCS, mu.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_hb = now
        if msg is not None:
            t = msg.get_type()
            if t == "STATUSTEXT":
                print(f"  autopilot says: {msg.text}")
            latest[t] = msg
        if now - last_print < 0.5:
            continue
        last_print = now
        parts = []
        hbm = latest.get("HEARTBEAT")
        if hbm:
            armed = bool(hbm.base_mode & mu.MAV_MODE_FLAG_SAFETY_ARMED)
            parts.append(f"mode {m.flightmode} {'ARMED' if armed else 'disarmed'}")
        att = latest.get("ATTITUDE")
        if att:
            parts.append(f"hdg {math.degrees(att.yaw) % 360:6.1f} roll {math.degrees(att.roll):5.1f} "
                         f"pitch {math.degrees(att.pitch):5.1f}")
        hud = latest.get("VFR_HUD")
        if hud:
            parts.append(f"ArduSub depth {-hud.alt:5.2f} m")
        for name in ("SCALED_PRESSURE", "SCALED_PRESSURE2", "SCALED_PRESSURE3"):
            p = latest.get(name)
            if p:
                parts.append(f"{name[-1] if name[-1].isdigit() else '1'}: {p.press_abs:8.1f} hPa {p.temperature / 100:4.1f}C")
        print(" | ".join(parts))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
