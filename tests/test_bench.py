"""Single-axis bench tests (auv/bench.py) against the simulator, with pushes injected."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from auv.bench import DepthTest, HeadingTest     # noqa: E402
from auv.config import load                      # noqa: E402
from auv.control import wrap180                  # noqa: E402
from auv.sim import SimClock, SimVehicle         # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def setup(cls, **kw):
    cfg = load(os.path.join(HERE, "..", "config.toml"))
    cfg.safety.kill_file = os.path.join(tempfile.mkdtemp(), "kill")
    clock = SimClock()
    v = SimVehicle(clock, log=lambda *_: None)
    t = cls(cfg, v, duration_s=40.0, flight_mode="STABILIZE", log=lambda *_: None, **kw)
    return cfg, clock, v, t


def run(cfg, clock, v, t, hook=None):
    cmds = []
    while True:
        v.poll()
        st = t.step(clock())
        if st == "RUN" and t.state_t != clock():   # skip the arming tick
            cmds.append(v.cmd)
        if st in ("DONE", "ABORT"):
            break
        if hook:
            hook(clock() - t.t0, st)
        clock.sleep(1 / cfg.safety.loop_hz)
    return cmds


class TestHeadingBench(unittest.TestCase):
    def test_recovers_from_sideways_push(self):
        cfg, clock, v, t = setup(HeadingTest, forward_power=0.2)
        pushed = {}
        def hook(el, st):
            if st == "RUN" and el > 25 and not pushed:
                v.state.heading = (v.state.heading + 40) % 360   # shove the bow 40 deg right
                pushed["t"] = el
        cmds = run(cfg, clock, v, t, hook)
        self.assertEqual(t.state, "DONE", t.reason)
        self.assertTrue(pushed)
        self.assertLess(abs(wrap180(v.state.heading - t.heading.setpoint)), cfg.heading.tolerance_deg)
        self.assertTrue(all(c[2] == 0.0 for c in cmds))          # vertical always neutral
        self.assertTrue(all(c[0] == 0.2 for c in cmds))          # slow forward
        self.assertFalse(v.state.armed)

    def test_kill_file_aborts(self):
        cfg, clock, v, t = setup(HeadingTest)
        def hook(el, st):
            if st == "RUN":
                open(cfg.safety.kill_file, "w").close()
        run(cfg, clock, v, t, hook)
        self.assertEqual(t.state, "ABORT")
        self.assertFalse(v.state.armed)


class TestDepthBench(unittest.TestCase):
    def test_returns_after_push_down(self):
        cfg, clock, v, t = setup(DepthTest, target_m=0.3)
        pushed = {}
        def hook(el, st):
            if st == "RUN" and el > 30 and not pushed:
                v.state.depth += 0.25                            # push it 25 cm deeper
                pushed["t"] = el
        cmds = run(cfg, clock, v, t, hook)
        self.assertEqual(t.state, "DONE", t.reason)
        self.assertTrue(pushed)
        self.assertLess(abs(v.state.depth - 0.3), 0.05)
        self.assertTrue(all(c[0] == 0.0 and c[3] == 0.0 for c in cmds))   # vertical thrusters only

    def test_stale_depth_aborts(self):
        cfg, clock, v, t = setup(DepthTest, target_m=0.3)
        orig, stale = v.poll, {}
        def poll():
            orig()
            if stale:
                v.state.depth_t = stale["t"]      # Bar30 stopped updating
        v.poll = poll
        def hook(el, st):
            if st == "RUN" and el > 15 and not stale:
                stale["t"] = clock()
        run(cfg, clock, v, t, hook)
        self.assertEqual(t.state, "ABORT")
        self.assertIn("depth", t.reason)


if __name__ == "__main__":
    unittest.main()
