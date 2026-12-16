"""Offline tests for the joystick panel (joystick.py) and the shared Pixhawk port lock."""
import os
import sys
import tempfile
import time
import unittest
from unittest import mock

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

import joystick                                    # noqa: E402
from auv.portlock import PortBusy, PortLock        # noqa: E402


class PortLockTests(unittest.TestCase):
    def test_one_holder_at_a_time(self):
        path = os.path.join(tempfile.mkdtemp(), "sub", "pixhawk.lock")
        a, b = PortLock(path), PortLock(path)
        self.assertIsNone(b.holder())
        a.acquire("the joystick")
        self.assertEqual(b.holder(), "the joystick")
        with self.assertRaises(PortBusy) as ctx:
            b.acquire("a run")
        self.assertIn("the joystick", str(ctx.exception))
        a.release()
        self.assertIsNone(b.holder())
        b.acquire("a run")
        self.assertEqual(a.holder(), "a run")
        b.release()


class JoystickTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.mkdtemp()
        self.kill = os.path.join(tmp, "kill")
        self.j = joystick.Joystick(sim=True)
        self.j.kill_file = self.kill
        self.j.start()
        self.addCleanup(self._stop)

    def _stop(self):
        self.j.stop.set()
        self.j.thread.join(2)

    def feed(self, seconds, surge=0.0, sway=0.0, yaw=0.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.j.set_cmd(surge, sway, yaw, "page1")
            time.sleep(0.05)

    def test_drive_no_depth(self):
        self.j.request("connect")
        self.feed(0.2)
        self.assertEqual(self.j.request("arm"), "armed")
        sent = []
        with mock.patch.object(self.j.v, "send_control", wraps=self.j.v.send_control) as sc:
            self.feed(0.3, surge=1.0, sway=-0.5, yaw=0.5)
            sent = [c.kwargs for c in sc.call_args_list]
        last = sent[-1]
        self.assertAlmostEqual(last["forward"], 0.4)       # default power limit 0.4
        self.assertAlmostEqual(last["lateral"], -0.2)
        self.assertAlmostEqual(last["yaw"], 0.2)
        self.assertTrue(all(c["vertical_down"] == 0.0 for c in sent))   # never any vertical thrust

    def test_arm_needs_live_centred_sticks(self):
        self.j.request("connect")
        with self.assertRaisesRegex(RuntimeError, "no stick commands"):
            self.j.request("arm")
        self.feed(0.1, surge=0.5)
        with self.assertRaisesRegex(RuntimeError, "centre"):
            self.j.request("arm")

    def test_stale_commands_neutral_then_disarm(self):
        self.j.request("connect")
        self.feed(0.2)
        self.j.request("arm")
        self.feed(0.2, surge=1.0)
        time.sleep(joystick.NEUTRAL_AFTER_S + 0.2)
        self.assertEqual(self.j.out, (0.0, 0.0, 0.0))
        self.assertTrue(self.j.v.state.armed)
        time.sleep(joystick.DISARM_AFTER_S - joystick.NEUTRAL_AFTER_S + 0.2)
        self.assertFalse(self.j.v.state.armed)

    def test_kill_file_and_kill_button(self):
        self.j.request("connect")
        self.feed(0.2)
        self.j.request("arm")
        open(self.kill, "w").close()
        self.feed(0.3, surge=1.0)
        self.assertFalse(self.j.v.state.armed)
        self.feed(0.1)
        self.j.request("arm")                  # ARM removes the old kill file
        self.assertFalse(os.path.exists(self.kill))
        self.j.kill("test")
        self.assertFalse(self.j.v.state.armed)

    def test_second_browser_cannot_steal_the_sticks(self):
        self.j.set_cmd(0, 0, 0, "page1")
        with self.assertRaisesRegex(RuntimeError, "another browser"):
            self.j.set_cmd(0.5, 0, 0, "page2")

    def test_clamps(self):
        self.j.set_cmd(5, -5, 2, "page1")
        self.assertEqual(self.j.cmd, (1.0, -1.0, 1.0))
        with self.assertRaises(ValueError):
            self.j.set_cmd(float("nan"), 0, 0, "page1")
        self.j.settings({"gain": 3, "yaw_gain": 0})
        self.assertEqual((self.j.gain, self.j.yaw_gain), (1.0, 0.05))
        with self.assertRaises(ValueError):
            self.j.settings({"flight_mode": "ALT_HOLD"})


if __name__ == "__main__":
    unittest.main()
