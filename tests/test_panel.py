"""Offline tests for the web panel's value handling (config.local.toml)."""
import os
import sys
import tempfile
import unittest
from unittest import mock

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

import panel                                                     # noqa: E402
from auv.config import load, local_path, write_overrides         # noqa: E402


class OverrideTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.local = os.path.join(self.tmp, "config.local.toml")
        for name, val in (("LOCAL", self.local), ("MISSIONS_DIR", os.path.join(self.tmp, "missions")),
                          ("STATE_FILE", os.path.join(self.tmp, "panel_state.json"))):
            p = mock.patch.object(panel, name, val)
            p.start()
            self.addCleanup(p.stop)

    def test_round_trip(self):
        write_overrides(self.local, {"mission": {"forward1_s": 7.5, "turn_direction": "ccw"},
                                     "depth": {"target_m": 0.3}})
        cfg = load(panel.CONFIG, self.local)
        self.assertEqual(cfg.mission.forward1_s, 7.5)
        self.assertEqual(cfg.mission.turn_direction, "ccw")
        self.assertEqual(cfg.depth.target_m, 0.3)

    def test_save_keeps_only_changes_and_validates(self):
        panel.save_params({"mission.forward1_s": "5", "mission.turn_deg": "180"})
        cfg = load(panel.CONFIG, self.local)
        self.assertEqual(cfg.mission.forward1_s, 5.0)
        self.assertNotIn("turn_deg", open(self.local).read())   # same as config.toml: not stored
        with self.assertRaises(ValueError):
            panel.save_params({"depth.target_m": "3"})           # deeper than max_depth_m
        with self.assertRaises(ValueError):
            panel.save_params({"mission.turn_direction": "left"})
        with self.assertRaises(ValueError):
            panel.save_params({"link.url": "/dev/null"})          # not editable from the panel
        self.assertEqual(load(panel.CONFIG, self.local).mission.forward1_s, 5.0)
        panel.save_params({"mission.forward1_s": "15"})           # back to default -> file removed
        self.assertFalse(os.path.exists(self.local))

    def test_two_missions_keep_their_own_values(self):
        panel.save_params({"mission.forward1_s": "9"})            # before any mission file exists
        panel.ensure_missions()                                    # both start from the values so far
        self.assertEqual(panel.active_mission(), 1)
        m1 = load(panel.CONFIG, self.local)
        self.assertEqual((m1.mission.forward1_s, m1.mission.end_action), (9.0, "surface"))
        panel.select_mission(2)
        m2 = load(panel.CONFIG, self.local)
        self.assertEqual((m2.mission.forward1_s, m2.mission.end_action), (9.0, "hold"))
        panel.save_params({"mission.hold_s": "20", "mission.forward2_s": "12"})
        panel.select_mission(1)
        self.assertEqual(load(panel.CONFIG, self.local).mission.forward2_s, 15.0)   # mission 1 untouched
        panel.select_mission(2)
        m2 = load(panel.CONFIG, self.local)
        self.assertEqual((m2.mission.hold_s, m2.mission.forward2_s), (20.0, 12.0))
        panel.reset_params()                                       # back to config.toml, ending kept
        m2 = load(panel.CONFIG, self.local)
        self.assertEqual((m2.mission.end_action, m2.mission.hold_s, m2.mission.forward1_s), ("hold", 20.0, 15.0))
        view = panel.params_view()
        self.assertEqual(view["mission"], 2)
        self.assertEqual([m["end"] for m in view["missions"]], ["comes up", "holds 20 s"])
        with self.assertRaises(ValueError):
            panel.save_params({"mission.hold_s": "500"})           # longer than the mission timeout

    def test_local_path_next_to_config(self):
        self.assertEqual(local_path("/x/y/config.toml"), "/x/y/config.local.toml")


if __name__ == "__main__":
    unittest.main()
