"""Offline tests: mission logic + safety paths against the simulator.
Run from the auv folder:  python3 -m unittest discover -s tests -v
"""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.config import Config, load                       # noqa: E402
from auv.control import wrap180                            # noqa: E402
from auv.mission import QualificationMission, run_loop     # noqa: E402
from auv.sim import SimClock, SimVehicle                   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def make(cfg=None, **sim_kw):
    cfg = cfg or load(os.path.join(HERE, "..", "config.toml"))
    cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
    clock = SimClock()
    v = SimVehicle(clock, log=lambda *_: None, **sim_kw)
    mission = QualificationMission(cfg, v, log=lambda *_: None)
    return cfg, clock, v, mission


def run_with_hook(cfg, clock, v, mission, hook=None, max_s=300):
    """Step manually so a test can inject faults; records a trace."""
    trace = []
    end = clock() + max_s
    while clock() < end:
        v.poll()
        st = mission.step(clock())
        trace.append((clock() - mission.t0, st, v.state.depth, v.state.heading, v.state.armed))
        if st in ("DONE", "ABORT"):
            break
        if hook:
            hook(clock() - mission.t0, st)
        clock.sleep(1 / cfg.safety.loop_hz)
    v.disarm()
    return trace


class TestControlMath(unittest.TestCase):
    def test_wrap(self):
        self.assertAlmostEqual(wrap180(190), -170)
        self.assertAlmostEqual(wrap180(-190), 170)
        self.assertAlmostEqual(wrap180(180), 180)
        self.assertAlmostEqual(wrap180(359 - 1), -2)


class TestMission(unittest.TestCase):
    def test_full_run_cw(self):
        cfg, clock, v, m = make()
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertFalse(v.state.armed)
        # never armed during the countdown
        self.assertTrue(all(not armed for t, st, *_x, armed in trace if st == "COUNTDOWN"))
        # once at depth: never near the surface, never too deep
        legs = [d for t, st, d, h, a in trace if st in ("FORWARD1", "STOP1", "TURN", "FORWARD2", "STOP2")]
        self.assertGreater(min(legs), cfg.depth.target_m - 0.1)
        self.assertLess(max(legs), cfg.depth.target_m + 0.1)
        # turned clockwise by ~180
        turned, prev = 0.0, None
        for t, st, d, h, a in trace:
            if prev is not None and st == "TURN":
                turned += wrap180(h - prev)
            prev = h
        self.assertGreater(turned, 150)
        self.assertLess(abs(wrap180(v.state.heading - (m.base_heading + 180))), 10)
        # both forward legs last their configured time
        for leg, dur in (("FORWARD1", cfg.mission.forward1_s), ("FORWARD2", cfg.mission.forward2_s)):
            ts = [t for t, st, *_ in trace if st == leg]
            self.assertAlmostEqual(ts[-1] - ts[0], dur, delta=0.15)

    def test_quick_turn_and_return_leg(self):
        # short stops, overshoot pulled back before leg 2, return heading held, comes back up
        cfg, clock, v, m = make(yaw_rate_max=120.0, yaw_tau=0.8)   # sluggish, overshoots
        logs = []
        m.log = logs.append
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertAlmostEqual(m.return_heading, (m.base_heading + 180) % 360)
        span = lambda name: [t for t, st, *_ in trace if st == name]
        for name, dur in (("STOP1", cfg.mission.stop_s), ("STOP2", cfg.mission.final_stop_s)):
            self.assertLess(span(name)[-1] - span(name)[0], dur + 0.1)
        # overshot past the goal during the turn, yet leg 2 starts inside the band
        overshoot = [wrap180(h - m.return_heading) for t, st, d, h, a in trace
                     if st == "TURN" and t > span("TURN")[0] + 1.0]
        self.assertGreater(max(overshoot), cfg.heading.tolerance_deg)
        fwd2 = [wrap180(h - m.return_heading) for t, st, d, h, a in trace if st == "FORWARD2"]
        self.assertLessEqual(abs(fwd2[0]), cfg.heading.tolerance_deg + 1)
        self.assertLess(max(abs(e) for e in fwd2), 8)
        # SURFACE: came back up to the start depth, then disarmed
        self.assertIn("SURFACE", [st for _, st, *_ in trace])
        self.assertLessEqual(trace[-1][2], m.start_depth + cfg.mission.surface_tolerance_m)
        self.assertFalse(v.state.armed)
        self.assertTrue(any("back at" in line for line in logs))

    def test_hold_at_end(self):
        cfg, clock, v, m = make()
        cfg.mission.end_action = "hold"
        cfg.mission.hold_s = 8.0
        cfg.validate()
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        states = [st for _, st, *_ in trace]
        self.assertNotIn("SURFACE", states)
        hold = [(t, d, h) for t, st, d, h, a in trace if st == "HOLD"]
        self.assertAlmostEqual(hold[-1][0] - hold[0][0], 8.0, delta=0.15)
        self.assertLess(max(abs(d - cfg.depth.target_m) for _, d, _ in hold), 0.1)       # stays down
        self.assertLess(max(abs(wrap180(h - m.return_heading)) for *_, h in hold), 10)  # and pointed
        self.assertFalse(v.state.armed)
        cfg.mission.hold_s = 200.0
        with self.assertRaises(ValueError):
            cfg.validate()                     # mission timeout must cover the hold

    def test_heading_captured_at_go_held_in_descent(self):
        # someone turns the vehicle 40 deg during the countdown: it comes back to the GO heading
        cfg, clock, v, m = make()

        def hook(t, st):
            if st == "COUNTDOWN" and t > 5 and not getattr(m, "_twisted", False):
                v.state.heading = (v.state.heading + 40) % 360
                m._twisted = True
        trace = run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertAlmostEqual(m.base_heading, 37.0, delta=1)                  # the heading at GO
        end_of_descent = [h for t, st, d, h, a in trace if st == "DESCEND"][-1]
        self.assertLess(abs(wrap180(end_of_descent - 37.0)), 6)

    def test_return_heading_is_calculated_from_base(self):
        # the current has swung the bow 20 deg when the turn starts: goal is still base + 180
        cfg, clock, v, m = make()

        def hook(t, st):
            if st == "STOP1" and not getattr(m, "_pushed", False):
                v.state.heading = (m.base_heading + 20) % 360
                m._pushed = True
        trace = run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertAlmostEqual(m.return_heading, (m.base_heading + 180) % 360)
        self.assertLess(abs(wrap180(v.state.heading - m.return_heading)), 10)

    def test_surface_timeout_still_disarms(self):
        cfg, clock, v, m = make()
        cfg.mission.surface_timeout_s = 1.0

        def hook(t, st):
            if st == "SURFACE":
                v.buoyancy = -2.0           # sinks hard: cannot come up in time
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertFalse(v.state.armed)

    def test_autopilot_mode_keeps_pilot_z_neutral(self):
        # ALT_HOLD treats any non-neutral z as pilot input and drops our depth target.
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.depth.mode = cfg.heading.mode = "autopilot"
        cfg.depth.source = "mavlink"
        cfg.validate()
        cfg, clock, v, m = make(cfg)
        self.assertEqual(cfg.flight_mode, "ALT_HOLD")
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertTrue(all(z == 0.0 for z in v.sent_z))
        self.assertAlmostEqual(v.depth_target, m.start_depth, delta=0.05)   # SURFACE brought it back up
        self.assertIsNotNone(v.heading_target)

    def test_companion_mode_full_run(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.depth.mode = cfg.heading.mode = "companion"
        cfg.validate()
        self.assertEqual(cfg.flight_mode, "STABILIZE")
        cfg, clock, v, m = make(cfg)
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertIsNone(v.depth_target)
        legs = [d for t, st, d, h, a in trace if st in ("FORWARD1", "TURN", "FORWARD2")]
        self.assertLess(max(abs(d - cfg.depth.target_m) for d in legs), 0.1)
        self.assertLess(abs(wrap180(v.state.heading - (m.base_heading + 180))), 10)

    def test_surface_run_depth_zero(self):
        # depth 0: no descent, vertical neutral, straight forward for the set time, heading held
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.depth.target_m = 0.0
        cfg.mission.turn_deg = 0.0
        cfg.mission.forward2_s = 0.0
        cfg.validate()
        self.assertTrue(cfg.surface_run)
        cfg, clock, v, m = make(cfg)
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        states = [st for _, st, *_ in trace]
        self.assertNotIn("DESCEND", states)
        self.assertNotIn("TURN", states)
        self.assertTrue(all(z == 0.0 for z in v.sent_z))
        self.assertLess(max(d for _, _, d, _, _ in trace), 0.1)     # stays at the surface
        ts = [t for t, st, *_ in trace if st == "FORWARD1"]
        self.assertAlmostEqual(ts[-1] - ts[0], cfg.mission.forward1_s, delta=0.15)
        hs = [h for _, st, _, h, _ in trace if st == "FORWARD1"]
        self.assertLess(max(abs(wrap180(h - m.base_heading)) for h in hs), 10)

    def test_manual_flight_mode(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.mission.flight_mode = "MANUAL"
        cfg.validate()
        self.assertEqual(cfg.flight_mode, "MANUAL")
        cfg, clock, v, m = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertEqual(v.state.mode, "MANUAL")
        cfg.mission.flight_mode = "ACRO"
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_natural_roll_is_not_a_tilt_fault(self):
        # rests rolled 50 deg (beyond max_tilt 45): tilt is measured from the start attitude
        cfg, clock, v, m = make()
        v.roll_offset = 50.0
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertAlmostEqual(m.tilt_ref[0], 50.0, delta=5)

    def test_tilt_change_after_arming_aborts(self):
        cfg, clock, v, m = make()

        def hook(t, st):
            if st == "FORWARD1":
                v.roll_offset = 60.0
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("tilt", m.reason)
        self.assertFalse(v.state.armed)

    def test_live_thrust_tuning(self):
        from auv import live
        cfg, clock, v, m = make()
        path = os.path.join(tempfile.mkdtemp(), "live.json")
        m.live = live.LiveTuning(path, log=lambda *_: None)
        seen = []

        def hook(t, st):
            if st == "FORWARD1" and not seen:
                live.write(path, {"forward_power": 0.8, "depth_max_out": 0.7, "bogus": 5, "hover_bias": 9})
                seen.append(t)
        trace = run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "DONE", m.reason)
        self.assertAlmostEqual(cfg.mission.forward_power, 0.8)
        self.assertAlmostEqual(m.depth.pid.max_out, 0.7)
        self.assertAlmostEqual(cfg.depth.hover_bias, 1.0)          # clamped
        self.assertEqual(m.fwd, 0.0)                                 # stopped at the end
        with self.assertRaises(ValueError):
            live.clean({"forward_power": "nan"})

    def test_depth_between_0_and_01_rejected(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.depth.target_m = 0.05
        with self.assertRaises(ValueError):
            cfg.validate()

    def test_defaults_are_pi_i2c_companion(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        self.assertEqual((cfg.depth.source, cfg.depth.mode, cfg.heading.mode), ("i2c", "companion", "companion"))
        self.assertEqual(cfg.flight_mode, "STABILIZE")

    def test_mode_combinations(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.heading.mode = "autopilot"
        with self.assertRaises(ValueError):
            cfg.validate()   # SET_ATTITUDE_TARGET is only honoured in ALT_HOLD
        cfg.heading.mode = "companion"
        cfg.depth.mode = "autopilot"
        with self.assertRaises(ValueError):
            cfg.validate()   # ALT_HOLD cannot use a Bar30 on the Pi's I2C
        cfg.depth.source = "mavlink"
        cfg.validate()       # ALT_HOLD depth + our own heading PID is allowed
        cfg, clock, v, m = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)

    def test_ccw_turn(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.mission.turn_direction = "ccw"
        cfg, clock, v, m = make(cfg)
        trace = run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "DONE", m.reason)
        turned, prev = 0.0, None
        for t, st, d, h, a in trace:
            if prev is not None and st == "TURN":
                turned += wrap180(h - prev)
            prev = h
        self.assertLess(turned, -150)

    def test_kill_file_aborts_and_disarms(self):
        cfg, clock, v, m = make()
        def hook(t, st):
            if st == "FORWARD1":
                open(cfg.safety.kill_file, "w").close()
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("kill file", m.reason)
        self.assertFalse(v.state.armed)

    def test_kill_file_during_countdown_never_arms(self):
        cfg, clock, v, m = make()
        def hook(t, st):
            if t > 2:
                open(cfg.safety.kill_file, "w").close()
        trace = run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertFalse(any(a for *_x, a in trace))

    def test_signal_stop(self):
        cfg, clock, v, m = make()
        def hook(t, st):
            if st == "TURN":
                m.stop_requested = True
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertFalse(v.state.armed)

    def test_lost_pixhawk_link_aborts(self):
        cfg, clock, v, m = make()
        def hook(t, st):
            if st == "FORWARD2":
                v.alive = False
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertTrue("heartbeat" in m.reason or "stale" in m.reason, m.reason)
        self.assertFalse(v.state.armed)

    def test_arm_refused(self):
        cfg, clock, v, m = make()
        v.arm_ok = False
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("arming", m.reason)

    def test_external_disarm_detected(self):
        cfg, clock, v, m = make()
        def hook(t, st):
            if st == "FORWARD1":
                v.state.armed = False
        run_with_hook(cfg, clock, v, m, hook)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("disarmed", m.reason)

    def test_too_deep_aborts(self):
        cfg, clock, v, m = make(buoyancy=-0.5)   # negatively buoyant: sinks
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertFalse(v.state.armed)

    def test_mission_timeout(self):
        cfg = load(os.path.join(HERE, "..", "config.toml"))
        cfg.mission.mission_timeout_s = 35
        cfg, clock, v, m = make(cfg)
        run_with_hook(cfg, clock, v, m)
        self.assertEqual(m.state, "ABORT")
        self.assertIn("timeout", m.reason)

    def test_exception_in_loop_disarms(self):
        cfg, clock, v, m = make()
        calls = {"n": 0}
        orig = v.poll
        def bad_poll():
            calls["n"] += 1
            if calls["n"] > 400:
                raise RuntimeError("serial unplugged")
            orig()
        v.poll = bad_poll
        with self.assertRaises(RuntimeError):
            run_loop(m, v, cfg.safety.loop_hz, clock=clock, sleep=clock.sleep)
        self.assertEqual(m.state, "ABORT")
        self.assertFalse(v.state.armed)

    def test_config_rejects_typos(self):
        path = os.path.join(tempfile.mkdtemp(), "c.toml")
        with open(path, "w") as fh:
            fh.write("[depth]\ntarget_mm = 0.5\n")
        with self.assertRaises(ValueError):
            load(path)

    def test_defaults_match_file(self):
        self.assertEqual(Config().depth.target_m, load(os.path.join(HERE, "..", "config.toml")).depth.target_m)


if __name__ == "__main__":
    unittest.main()
