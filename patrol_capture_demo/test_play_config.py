"""Offline tests for capture mode selection and automatic mission arguments."""
import math
from pathlib import Path
import unittest

from play_config import resolve_view, patrol_command, initial_pose_ok


class PlayConfigTests(unittest.TestCase):
    def test_default_views(self):
        self.assertEqual(resolve_view("navigation", "auto"), "patrol")
        self.assertEqual(resolve_view("slam", "auto"), "slam")

    def test_reject_cross_mode_views(self):
        for mode, view in (("navigation", "slam"), ("slam", "amcl")):
            with self.assertRaises(ValueError):
                resolve_view(mode, view)

    def test_navigation_uses_all_six_original_waypoints(self):
        cmd = patrol_command(Path("/repo"), "navigation")
        self.assertEqual(cmd[cmd.index("--limit") + 1], "6")
        self.assertEqual(cmd[cmd.index("--points") + 1], "/repo/src/solvent/config/patrol_points.yaml")
        self.assertIn("--capture-status", cmd)
        self.assertIn("--execute", cmd)

    def test_slam_never_uses_fixed_map_waypoints(self):
        self.assertIsNone(patrol_command(Path("/repo"), "slam"))

    def test_initial_pose_guard(self):
        self.assertTrue(initial_pose_ok(1.0, 6.0, 0.0))
        self.assertTrue(initial_pose_ok(1.1, 6.1, 2 * math.pi))
        self.assertFalse(initial_pose_ok(2.0, 6.0, 0.0))
        self.assertFalse(initial_pose_ok(1.0, 6.0, math.pi))
        self.assertFalse(initial_pose_ok(float("nan"), 6.0, 0.0))


if __name__ == "__main__":
    unittest.main()
