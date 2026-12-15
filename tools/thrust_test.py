#!/usr/bin/env python3
"""Vertical thrust test: arm, push straight DOWN at a fixed thrust for a few
seconds (no PID, no forward, no yaw), show depth and the thruster PWM that
ArduSub actually outputs, then disarm.

It answers "is the software capping the thrust, or is the vehicle too buoyant?":
* PWM on the vertical thrusters (outputs 7-10 = motors 5-8) near 1100 or 1900
  (400 us from 1500) = full thrust is being commanded. If the vehicle still
  does not sink, it is too buoyant or a thruster pushes the wrong way / is not
  connected (watch each one, or use QGC's motor test).
* PWM only ~200 us from 1500 = ArduSub halves the command: JS_GAIN_DEFAULT,
  JS_THR_GAIN or RC3_MIN/MAX (python3 tools/set_pixhawk_params.py).

    python3 tools/thrust_test.py                     # thrust = depth.max_out, mode = mission.flight_mode, 5 s
    python3 tools/thrust_test.py --vertical 1.0 --seconds 4 --mode MANUAL
    python3 tools/thrust_test.py --sim

Vehicle in the water, floating at the surface. Same kill paths as the mission
(Ctrl-C, kill file, physical switch, panel KILL); aborts deeper than
safety.max_depth_m. Started from the web panel by THRUST TEST (no prompts).
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from datetime import datetime

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)

from auv.config import load, local_path  # noqa: E402

VERTICAL_OUTPUTS = (7, 8, 9, 10)   # motors 5-8 of Vectored6DOF on outputs 7-10


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vertical", type=float, default=None, help="thrust down 0..1 (default depth.max_out)")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--mode", default=None, choices=("STABILIZE", "MANUAL"),
                    help="ArduSub mode (default mission.flight_mode)")
    ap.add_argument("--countdown", type=float, default=3.0)
    ap.add_argument("--no-prompt", action="store_true", help="no Enter / GO prompts (web panel)")
    ap.add_argument("--status-file")
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args()

    path = os.path.join(ROOT, "config.toml")
    cfg = load(path, local_path(path))
    vertical = cfg.depth.max_out if a.vertical is None else a.vertical
    mode = a.mode or cfg.mission.flight_mode
    if not 0.0 < vertical <= 1.0 or not 0.5 <= a.seconds <= 15.0:
        raise SystemExit("--vertical must be 0..1 and --seconds 0.5..15")

    os.makedirs(os.path.join(ROOT, "logs"), exist_ok=True)
    log_fh = open(os.path.join(ROOT, "logs", f"thrust_{datetime.now():%Y%m%d_%H%M%S}.log"), "w")

    def log(msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {msg}"
        print(line, flush=True)
        log_fh.write(line + "\n")
        log_fh.flush()

    status = {"phase": "thrust test"}

    def publish(**kw) -> None:
        if not a.status_file:
            return
        status.update(kw)
        tmp = a.status_file + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(status, fh)
        os.replace(tmp, a.status_file)

    kill_file = cfg.safety.kill_file
    if os.path.exists(kill_file):
        log(f"kill file {kill_file} exists; remove it first"); return 2

    if a.sim:
        from auv.sim import SimClock, SimVehicle
        clock = SimClock()
        v = SimVehicle(clock, log=log)
        now_fn = clock

        def sleep_fn(sec):
            clock.sleep(sec); time.sleep(sec)
    else:
        from auv.vehicle import MavVehicle
        reader = None
        if cfg.depth.source == "i2c":
            from auv.bar30 import Bar30, Bar30Reader
            reader = Bar30Reader(Bar30(bus=cfg.depth.i2c_bus, model=cfg.depth.bar30_model, log=log), log=log).start()
        v = MavVehicle(cfg.link, cfg.depth.water_density, log=log, depth_mode=cfg.depth.mode,
                       depth_reader=reader)
        now_fn, sleep_fn = time.monotonic, time.sleep

    stop = {"why": None}

    def on_signal(_s, _f):
        stop["why"] = "operator stop (signal)"
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    publish(state="connecting")
    v.connect()
    if v.state.armed:
        log("vehicle already armed: disarm it first"); return 2
    if not a.sim and not a.no_prompt:
        input("Vehicle floating AT THE SURFACE? Enter zeroes depth...")
    v.calibrate_surface(3.0)
    log(f"thrust test: {vertical:.2f} down for {a.seconds:.1f} s in {mode}, arming in {a.countdown:.0f} s")
    if not a.sim and not a.no_prompt and input("Type GO to arm: ").strip() != "GO":
        log("not started"); return 0

    max_depth, pwm_seen = 0.0, []
    armed_at = None
    result = "DONE"
    try:
        end_cd = now_fn() + a.countdown
        while now_fn() < end_cd:
            v.poll(); v.neutral()
            if stop["why"] or os.path.exists(kill_file):
                stop["why"] = stop["why"] or "kill file"; break
            publish(state="COUNTDOWN", t=round(end_cd - now_fn(), 1))
            sleep_fn(0.05)
        if not stop["why"]:
            if not v.set_mode(mode):
                raise RuntimeError(f"could not set mode {mode}")
            if not v.arm(cfg.safety.arm_timeout_s):
                raise RuntimeError("arming refused (check the pre-arm messages in QGC)")
            armed_at = now_fn()
            log("armed: pushing down")
        last_print = 0.0
        while armed_at is not None and now_fn() - armed_at < a.seconds:
            v.poll()
            v.send_control(vertical_down=vertical)
            s, t = v.state, now_fn() - armed_at
            if stop["why"] or os.path.exists(kill_file):
                stop["why"] = stop["why"] or "kill file"; break
            if t > 1.0 and not s.armed:
                stop["why"] = "vehicle disarmed (kill switch or failsafe)"; break
            if s.depth == s.depth:
                max_depth = max(max_depth, s.depth)
                if s.depth > cfg.safety.max_depth_m:
                    stop["why"] = f"depth {s.depth:.2f} m beyond {cfg.safety.max_depth_m} m"; break
            pwm = list(s.servo[2:10]) if s.servo else None
            if pwm:
                pwm_seen.append(pwm)
            if t - last_print >= 0.25:
                last_print = t
                vert_pwm = " ".join(str(s.servo[o - 1]) for o in VERTICAL_OUTPUTS) if s.servo else "n/a"
                log(f"t {t:4.1f}s  depth {s.depth:+.2f} m  vertical PWM (out 7-10) {vert_pwm}")
                publish(state="PUSHING DOWN", t=round(t, 1), depth=round(s.depth, 3) if s.depth == s.depth else None,
                        vert=vertical, pwm=pwm, armed=bool(s.armed), mode=s.mode,
                        pressure=round(s.pressure_hpa, 1) if s.pressure_hpa == s.pressure_hpa else None,
                        surface=round(v.surface_hpa, 1) if getattr(v, "surface_hpa", None) else None)
            sleep_fn(0.05)
    except Exception as exc:
        stop["why"] = f"error: {exc}"
    finally:
        v.disarm()
    if stop["why"]:
        result = "ABORT"
        log(f"ABORT: {stop['why']}")
    log(f"disarmed. deepest {max_depth:.2f} m")
    if pwm_seen:
        avg = [sum(col) / len(col) for col in zip(*pwm_seen)]
        log("average PWM outputs 3-10: " + "  ".join(f"{o}:{p:.0f}" for o, p in zip(range(3, 11), avg)))
        vert = [abs(avg[o - 3] - 1500) for o in VERTICAL_OUTPUTS]
        log(f"vertical thrusters at {min(vert):.0f}..{max(vert):.0f} us from neutral (400 = full)")
        if max(vert) < 300:
            log("=> ArduSub is NOT giving full thrust: run python3 tools/set_pixhawk_params.py "
                "(JS_GAIN_DEFAULT, JS_THR_GAIN, RC3_MIN/MAX), apply, reboot the Pixhawk")
        else:
            log("=> full thrust is commanded. If it did not sink: too buoyant, or a vertical thruster "
                "spins the wrong way / is not connected (check each one with QGC's motor test)")
    elif not a.sim:
        log("no SERVO_OUTPUT_RAW received from the Pixhawk, cannot show PWM")
    publish(phase="finished", state=result, reason=stop["why"] or "", armed=False, max_depth=round(max_depth, 2))
    return 0 if result == "DONE" else 1


if __name__ == "__main__":
    sys.exit(main())
