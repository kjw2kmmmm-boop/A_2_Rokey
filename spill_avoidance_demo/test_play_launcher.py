"""Offline tests for the supervisor's environment, path and process utilities."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import subprocess
import sys

from run_play_test import environment, locate_isaac, read_state, stop


class PlayLauncherTest(unittest.TestCase):
    def test_domain_and_clean_python_environment(self):
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "109", "PYTHONPATH": "wrong",
                                    "ROS_DISTRO": "jazzy", "LD_LIBRARY_PATH": "wrong"}):
            env = environment()
        self.assertEqual(env["ROS_DOMAIN_ID"], "108")
        self.assertEqual(env["RMW_IMPLEMENTATION"], "rmw_fastrtps_cpp")
        for name in ("PYTHONPATH", "ROS_DISTRO", "LD_LIBRARY_PATH"):
            self.assertNotIn(name, env)

    def test_explicit_path(self):
        with tempfile.TemporaryDirectory() as d:
            launcher = Path(d) / "isaac-sim.sh"
            launcher.touch()
            self.assertEqual(locate_isaac(d), launcher.resolve())
            self.assertEqual(locate_isaac(str(launcher)), launcher.resolve())

    def test_invalid_path(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(RuntimeError):
                locate_isaac(d)

    def test_status_file(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "state"
            self.assertEqual(read_state(p), "")
            p.write_text("playing\n")
            self.assertEqual(read_state(p), "playing")

    def test_stop_process_group(self):
        proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"],
                                start_new_session=True,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            stop(proc)
            self.assertIsNotNone(proc.poll())
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()


if __name__ == "__main__":
    unittest.main()
