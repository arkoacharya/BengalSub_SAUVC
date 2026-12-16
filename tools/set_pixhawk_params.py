#!/usr/bin/env python3
"""Set the ArduSub parameters this vehicle needs. Never arms.

1. Thrusters: move the 8 Vectored6DOF thrusters from outputs 1-8 to outputs 3-10.

On a Pixhawk 6X, outputs 1-8 are the MAIN (I/O) pins and outputs 9-16 the AUX
(FMU) pins, so "outputs 3-10" = MAIN 3..8 + AUX 1..2. Thruster N (ArduSub's
motor number in the frame diagram) must be plugged into output N+2.

2. Pi-side control: every MANUAL_CONTROL axis reaches the motors in full
   (JS_GAIN_DEFAULT, JS_GAIN_MAX, JS_THR_GAIN = 1.0; RC3-6 range 1100..1900).
   ArduSub multiplies each axis by the joystick gain (JS_GAIN_DEFAULT, default
   0.5) and drops small inputs in the RC dead zones (30-40 us by default), which
   would swallow the small corrections of the depth and heading PIDs on the Pi.

3. SYSID_MYGCS = 255: ArduSub only accepts MANUAL_CONTROL from this system id.

Without --apply it only shows the current and wanted values.

    python3 tools/set_pixhawk_params.py                 # show
    python3 tools/set_pixhawk_params.py --apply         # write, read back, then reboot the Pixhawk
"""
import argparse
import time

from pymavlink import mavutil

FIRST_OUTPUT = 3                 # thruster 1 -> SERVO3
MOTOR1_FUNCTION = 33             # SERVOn_FUNCTION: 33..40 = Motor1..Motor8


INT16, REAL32 = mavutil.mavlink.MAV_PARAM_TYPE_INT16, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
FLOAT_PARAMS = {"JS_GAIN_DEFAULT", "JS_GAIN_MAX", "JS_THR_GAIN"}


def wanted():
    p = {"SERVO1_FUNCTION": 0, "SERVO2_FUNCTION": 0}       # 0 = disabled (free for lights etc. later)
    for n in range(8):
        out = FIRST_OUTPUT + n
        p[f"SERVO{out}_FUNCTION"] = MOTOR1_FUNCTION + n
        # Blue Robotics Basic ESC range; ArduPilot's defaults, set so AUX 1-2 match MAIN.
        p[f"SERVO{out}_MIN"] = 1100
        p[f"SERVO{out}_MAX"] = 1900
        p[f"SERVO{out}_TRIM"] = 1500
    # Throttle reaching the motors = 1500 - 400 * JS_GAIN * JS_THR_GAIN for full down,
    # so both must be 1.0 for the full 1100..1900 us. JS_GAIN_DEFAULT is only used if it
    # lies within JS_GAIN_MIN..JS_GAIN_MAX, and only read at boot.
    p["JS_GAIN_DEFAULT"] = 1.0
    p["JS_GAIN_MAX"] = 1.0
    p["JS_THR_GAIN"] = 1.0
    for ch in (3, 4, 5, 6):        # throttle, yaw, forward, lateral
        p[f"RC{ch}_DZ"] = 0
        # norm_input() scales the override by these: a range calibrated wider than
        # 1100..1900 (e.g. 1000..2000 from an RC calibration) loses thrust at full stick.
        p[f"RC{ch}_MIN"] = 1100
        p[f"RC{ch}_MAX"] = 1900
        p[f"RC{ch}_TRIM"] = 1500
    p["SYSID_MYGCS"] = 255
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
        if cur is None:
            print(f"{name:18s} not found on this firmware: set it by hand in QGC if it was renamed")
            continue
        same = abs(cur - value) < 1e-3
        mark = "ok" if same else "CHANGE"
        print(f"{name:18s} now {cur:>7g}  want {value:>7g}  {mark}")
        if not same and a.apply:
            m.param_set_send(name, value, REAL32 if name in FLOAT_PARAMS else INT16)
            time.sleep(0.1)
            back = read_param(m, name)
            if back is None or abs(back - value) > 1e-3:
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
