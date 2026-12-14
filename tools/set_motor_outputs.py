#!/usr/bin/env python3
"""Move the 8 Vectored6DOF thrusters from Pixhawk outputs 1-8 to outputs 3-10.

On a Pixhawk 6X, outputs 1-8 are the MAIN (I/O) pins and outputs 9-16 the AUX
(FMU) pins, so "outputs 3-10" = MAIN 3..8 + AUX 1..2. Thruster N (ArduSub's
motor number in the frame diagram) must be plugged into output N+2.

Never arms. Without --apply it only shows the current and wanted values.

    python3 tools/set_motor_outputs.py                 # show
    python3 tools/set_motor_outputs.py --apply         # write, read back, then reboot the Pixhawk
"""
import argparse
import time

from pymavlink import mavutil

FIRST_OUTPUT = 3                 # thruster 1 -> SERVO3
MOTOR1_FUNCTION = 33             # SERVOn_FUNCTION: 33..40 = Motor1..Motor8


def wanted():
    p = {"SERVO1_FUNCTION": 0, "SERVO2_FUNCTION": 0}       # 0 = disabled (free for lights etc. later)
    for n in range(8):
        out = FIRST_OUTPUT + n
        p[f"SERVO{out}_FUNCTION"] = MOTOR1_FUNCTION + n
        # Blue Robotics Basic ESC range; ArduPilot's defaults, set so AUX 1-2 match MAIN.
        p[f"SERVO{out}_MIN"] = 1100
        p[f"SERVO{out}_MAX"] = 1900
        p[f"SERVO{out}_TRIM"] = 1500
    return p


def read_param(m, name, timeout=3.0):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is not None and msg.param_id == name:
            return msg.param_value
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--apply", action="store_true", help="write the parameters (vehicle must be disarmed)")
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.url, baud=a.baud, source_system=255, source_component=191)
    hb = m.wait_heartbeat(timeout=15)
    if hb is None:
        raise SystemExit("No heartbeat. Check the cable, the URL and that nothing else holds the port.")
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        raise SystemExit("Vehicle is ARMED. Disarm before changing outputs.")

    changed = 0
    for name, value in wanted().items():
        cur = read_param(m, name)
        mark = "ok" if cur is not None and int(cur) == value else "CHANGE"
        print(f"{name:18s} now {cur if cur is None else int(cur)!s:>6}  want {value:>6}  {mark}")
        if mark == "CHANGE" and a.apply:
            m.param_set_send(name, value, mavutil.mavlink.MAV_PARAM_TYPE_INT16)
            time.sleep(0.1)
            back = read_param(m, name)
            if back is None or int(back) != value:
                raise SystemExit(f"  {name} did not stick (read back {back}). Stopped.")
            changed += 1
    if not a.apply:
        print("\nNothing written. Run again with --apply to write these.")
    elif changed:
        print(f"\nWrote {changed} parameters. Reboot the Pixhawk, then check every thruster with "
              "QGC's motor test (vehicle in water).")
    else:
        print("\nAlready set; nothing to do.")


if __name__ == "__main__":
    main()
