#!/usr/bin/env python3
"""Single-axis tests on the real vehicle (or --sim), to check one controller at a time.

    python3 tools/bench_test.py heading               # slow forward + heading hold, vertical neutral
    python3 tools/bench_test.py heading --power 0     # hold heading in place, no forward
    python3 tools/bench_test.py heading --mode MANUAL # vertical thrusters fully off (no levelling)
    python3 tools/bench_test.py depth --depth 0.3     # hold 0.3 m with the vertical thrusters only
    python3 tools/bench_test.py depth --sim           # try it in the simulator first

Gains come from config.toml ([heading] / [depth]), so what you tune here is what
the mission uses. Nothing arms before you type GO; then a countdown runs.
Stop any time: Ctrl-C, `touch /tmp/auv_kill`, or the physical kill switch.
A CSV is written to logs/ for tuning.
"""
from __future__ import annotations

import argparse
import os
import signal
import sys
import time
from datetime import datetime

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)

from auv.bench import DepthTest, HeadingTest     # noqa: E402
from auv.config import load, local_path          # noqa: E402
from auv.mission import run_loop                 # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("test", choices=("heading", "depth"))
    ap.add_argument("--config", default=os.path.join(ROOT, "config.toml"))
    ap.add_argument("--duration", type=float, default=60.0, help="seconds to run after arming (default 60)")
    ap.add_argument("--power", type=float, default=0.2, help="heading test: forward power 0..0.5 (default 0.2)")
    ap.add_argument("--depth", type=float, default=0.3, help="depth test: target depth in m (default 0.3)")
    ap.add_argument("--mode", default=None, choices=("STABILIZE", "MANUAL"),
                    help="ArduSub mode (default: mission.flight_mode, as in the mission)")
    ap.add_argument("--countdown", type=float, default=None, help="seconds between GO and arming")
    ap.add_argument("--sim", action="store_true", help="run against the built-in simulator")
    a = ap.parse_args()

    cfg = load(a.config, local_path(a.config))   # values set in the web panel apply here too
    if a.mode is None:
        a.mode = cfg.mission.flight_mode
    if a.countdown is not None:
        cfg.mission.start_delay_s = a.countdown
    if not 0.0 <= a.power <= 0.5:
        raise SystemExit("--power must be within 0..0.5")
    if a.test == "depth":
        if cfg.depth.mode != "companion":
            raise SystemExit('the depth test runs the Pi\'s depth PID: set depth.mode = "companion"')
        if not 0.1 <= a.depth < cfg.safety.max_depth_m:
            raise SystemExit(f"--depth must be 0.1 .. below safety.max_depth_m ({cfg.safety.max_depth_m})")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = os.path.join(ROOT, "logs")
    os.makedirs(log_dir, exist_ok=True)
    log_fh = open(os.path.join(log_dir, f"bench_{a.test}_{stamp}.log"), "w")

    def log(msg: str) -> None:
        line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {msg}"
        print(line, flush=True)
        log_fh.write(line + "\n")
        log_fh.flush()

    if os.path.exists(cfg.safety.kill_file):
        log(f"Kill file {cfg.safety.kill_file} exists. Remove it (rm {cfg.safety.kill_file}) and start again.")
        return 2

    if a.sim:
        from auv.sim import SimClock, SimVehicle
        clock = SimClock()
        vehicle = SimVehicle(clock, log=log)
        clock_fn, sleep_fn = clock, clock.sleep
    else:
        from auv.vehicle import MavVehicle
        reader, depth_mode = None, "none"
        if a.test == "depth":
            depth_mode = "companion"
            if cfg.depth.source == "i2c":
                from auv.bar30 import Bar30, Bar30Reader
                reader = Bar30Reader(Bar30(bus=cfg.depth.i2c_bus, model=cfg.depth.bar30_model, log=log),
                                     log=log).start()
        vehicle = MavVehicle(cfg.link, cfg.depth.water_density, log=log, depth_mode=depth_mode,
                             depth_reader=reader)
        clock_fn, sleep_fn = time.monotonic, time.sleep

    vehicle.connect()
    if vehicle.state.armed:
        log("Vehicle is already armed. Disarm it first.")
        return 2
    if a.test == "depth":
        if not a.sim:
            input("Vehicle floating AT THE SURFACE? Press Enter to zero depth...")
        vehicle.calibrate_surface(3.0)
    vehicle.poll()
    s = vehicle.state
    log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
    if a.test == "heading":
        log(f"plan: {a.mode}, lock heading at arming, forward {a.power:.2f}, vertical neutral, {a.duration:.0f}s")
        cls, kw = HeadingTest, dict(forward_power=a.power)
    else:
        log(f"plan: {a.mode}, hold {a.depth:.2f} m with vertical thrusters only, {a.duration:.0f}s, "
            f"abort beyond {cfg.safety.max_depth_m} m")
        cls, kw = DepthTest, dict(target_m=a.depth)

    if not a.sim:
        if input("Type GO to arm and start (anything else exits): ").strip() != "GO":
            log("Not started. Vehicle was not armed.")
            return 0

    csv_path = os.path.join(log_dir, f"bench_{a.test}_{stamp}{'_sim' if a.sim else ''}.csv")
    test = cls(cfg, vehicle, duration_s=a.duration, flight_mode=a.mode, log=log, csv_path=csv_path, **kw)

    def on_signal(signum, _frame):
        test.stop_requested = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    final = run_loop(test, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn)
    log(f"finished: {final} {test.reason}".rstrip())
    log(f"telemetry: {csv_path}")
    return 0 if final == "DONE" else 1


if __name__ == "__main__":
    sys.exit(main())
