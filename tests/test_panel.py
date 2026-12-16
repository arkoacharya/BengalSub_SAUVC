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
        p = mock.patch.object(panel, "LOCAL", self.local)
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

    def test_local_path_next_to_config(self):
        self.assertEqual(local_path("/x/y/config.toml"), "/x/y/config.local.toml")


if __name__ == "__main__":
    unittest.main()
