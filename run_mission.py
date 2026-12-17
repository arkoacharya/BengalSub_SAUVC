#!/usr/bin/env python3
"""Qualification run: descend, hold depth + heading, 15 s forward, stop,
180 deg turn, 15 s forward, surface.

The vehicle is NEVER armed until the operator types GO.
Stop at any time: Ctrl-C, `kill <pid>`, or `touch /tmp/auv_kill`
(and the physical kill switch, which is the real safety device).

    python3 run_mission.py                 # real vehicle, uses config.toml
    python3 run_mission.py --sim           # simulated vehicle, runs instantly

Values saved from the web panel (config.local.toml) override config.toml.
The web panel (panel.py) starts this script with --no-prompt: pressing RUN
in the panel is the GO.
"""
from __future__ import annotations

import argparse
import json
import traceback
import os
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from auv.config import load, local_path           # noqa: E402
from auv.mission import QualificationMission, run_loop  # noqa: E402
from auv.runlog import RunLog                     # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=os.path.join(HERE, "config.toml"))
    ap.add_argument("--sim", action="store_true", help="run against the built-in simulator")
    ap.add_argument("--realtime", action="store_true", help="with --sim: run at wall-clock speed")
    ap.add_argument("--no-prompt", action="store_true",
                    help="no Enter / GO prompts: zero depth and start at once (used by the web panel)")
    ap.add_argument("--status-file", help="write live status as JSON here (used by the web panel)")
    ap.add_argument("--live-file", help="pick up live thrust tuning from this JSON file (web panel sliders)")
    args = ap.parse_args()

    status = {"phase": "starting", "sim": args.sim}

    def publish(**kw) -> None:
        if not args.status_file:
            return
        status.update(kw, wall=time.time())
        tmp = args.status_file + ".tmp"
        try:
            with open(tmp, "w") as fh:
                json.dump(status, fh)
            os.replace(tmp, args.status_file)
        except OSError:
            pass

    publish()
    overrides = local_path(args.config)
    cfg = load(args.config, overrides)
    rl = RunLog("run", sim=args.sim)
    log = rl.log
    rl.save_config(cfg)
    publish(log_dir=rl.name)
    outcome = {"result": "ERROR", "reason": "stopped before the mission started"}
    try:
        code = _run(args, cfg, rl, log, publish, outcome)
    except BaseException as exc:
        log(f"ERROR: {exc!r}")
        log(traceback.format_exc().rstrip())
        outcome.update(reason=repr(exc))
        raise
    finally:
        rl.finish(outcome["result"], outcome["reason"])
    return code


def _run(args, cfg, rl, log, publish, outcome) -> int:
    overrides = local_path(args.config)
    if os.path.exists(overrides):
        log(f"using values from {os.path.basename(overrides)} (set in the web panel) over config.toml")
    if os.path.exists(cfg.safety.kill_file):
        log(f"Kill file {cfg.safety.kill_file} exists. Remove it (rm {cfg.safety.kill_file}) and start again.")
        outcome.update(reason="kill file present")
        return 2

    if args.sim:
        from auv.sim import SimClock, SimVehicle
        clock = SimClock()
        vehicle = SimVehicle(clock, log=log)
        clock_fn, sleep_fn = clock, clock.sleep
        if args.realtime:
            def sleep_fn(sec: float) -> None:
                clock.sleep(sec)
                time.sleep(max(sec, 0.001))
    else:
        from auv.vehicle import MavVehicle
        reader = None
        if cfg.depth.source == "i2c":
            from auv.bar30 import Bar30, Bar30Reader
            reader = Bar30Reader(Bar30(bus=cfg.depth.i2c_bus, model=cfg.depth.bar30_model, log=log), log=log).start()
            log(f"Bar30 on I2C bus {cfg.depth.i2c_bus} started")
        vehicle = MavVehicle(cfg.link, cfg.depth.water_density, log=log, depth_mode=cfg.depth.mode,
                             depth_reader=reader, tlog_path=rl.path("mavlink.tlog"))
        clock_fn, sleep_fn = time.monotonic, time.sleep

    publish(phase="connecting")
    vehicle.connect()
    if vehicle.state.armed:
        log("Vehicle is already armed. Disarm it first."); return 2
    # Lock the heading now, the moment the run is confirmed (panel CONFIRM / start of the
    # script), so pointing the vehicle at the gate before pressing it is what counts.
    t_end = clock_fn() + 1.5
    while not vehicle.state.att_t and clock_fn() < t_end:
        vehicle.poll()
        sleep_fn(0.02)
    confirm_heading = vehicle.state.heading if vehicle.state.att_t else None
    if confirm_heading is not None:
        log(f"heading locked at confirm: {confirm_heading:.1f} deg (held from arming, descent included)")

    if not args.sim and not args.no_prompt:
        input("Vehicle floating AT THE SURFACE, Bar30 just under water? Press Enter to zero depth...")
    elif cfg.depth.mode == "autopilot":
        log("sim: ArduSub ALT_HOLD is imitated by the simulator")
    publish(phase="zeroing depth")
    if args.no_prompt:
        log("zeroing depth: keep the vehicle floating at the surface for 3 s")
    vehicle.calibrate_surface(3.0)
    vehicle.poll()
    s = vehicle.state
    m = cfg.mission
    log(f"heading {s.heading:.1f} deg | depth {s.depth:.2f} m | mode {s.mode}")
    log(f"control: ArduSub mode {cfg.flight_mode}, Bar30 via {cfg.depth.source}, depth hold by {cfg.depth.mode}, "
        f"heading hold by {cfg.heading.mode}")
    log(f"plan: depth {'0 (SURFACE RUN, no descent)' if cfg.surface_run else str(cfg.depth.target_m) + ' m'}, fwd {m.forward1_s}s @ {m.forward_power}, "
        f"stop {m.stop_s}s, turn {m.turn_deg} {m.turn_direction}, fwd {m.forward2_s}s, stop {m.final_stop_s}s, "
        f"{'hold ' + format(m.hold_s, 'g') + 's' if m.end_action == 'hold' else ('disarm' if cfg.surface_run else 'surface')}, "
        f"timeout {m.mission_timeout_s}s")

    if not args.sim and not args.no_prompt:
        answer = input("Type GO to arm and start (anything else exits): ").strip()
        if answer != "GO":
            log("Not started. Vehicle was not armed."); return 0

    csv_path = rl.path("telemetry.csv")
    mission = QualificationMission(cfg, vehicle, log=log, csv_path=csv_path)
    if confirm_heading is not None and args.no_prompt:
        mission.base_heading = confirm_heading      # panel: CONFIRM is the GO
    if args.live_file:
        from auv.live import LiveTuning
        mission.live = LiveTuning(args.live_file, log=log)

    def on_signal(signum, _frame):
        mission.stop_requested = True   # the loop aborts and disarms on its next tick
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    last_pub = [0.0]

    def r(x, n):
        """Round for JSON; None for missing or NaN (browsers reject NaN in JSON)."""
        return None if x is None or x != x else round(x, n)

    def on_tick(ms: QualificationMission) -> None:
        now = time.monotonic()
        if now - last_pub[0] < 0.2 and ms.state not in ("DONE", "ABORT"):
            return
        last_pub[0] = now
        st = vehicle.state
        t = clock_fn()
        publish(phase="running", state=ms.state, reason=ms.reason,
                t=round(t - ms.t0, 1) if ms.t0 is not None else 0.0,
                in_state=round(t - ms.state_t, 1),
                depth=r(st.depth, 3), depth_sp=0.0 if cfg.surface_run else r(ms.depth.setpoint, 3),
                heading=r(st.heading, 1),
                heading_sp=r(ms.heading.setpoint, 1) if ms.base_heading is not None else None,
                roll=r(st.roll, 1), pitch=r(st.pitch, 1),
                armed=bool(st.armed), mode=st.mode, fwd=ms.fwd, vert=r(ms.vert, 2),
                pressure=r(st.pressure_hpa, 1), surface=r(getattr(vehicle, "surface_hpa", None), 1),
                pwm=list(st.servo[2:10]) if st.servo else None)

    final = run_loop(mission, vehicle, cfg.safety.loop_hz, clock=clock_fn, sleep=sleep_fn, on_tick=on_tick)
    publish(phase="finished", state=final, reason=mission.reason, armed=bool(vehicle.state.armed))
    outcome.update(result=final, reason=mission.reason)
    log(f"finished: {final} {mission.reason}".rstrip())
    log(f"logs: {rl.dir}")
    if args.sim:
        log(f"sim: travelled {vehicle.x:.1f} m, final heading {vehicle.state.heading:.1f} deg")
    return 0 if final == "DONE" else 1


if __name__ == "__main__":
    sys.exit(main())
