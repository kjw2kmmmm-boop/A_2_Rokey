"""Offline builder checks against a fixture, not the upstream repository."""
import importlib.util
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parent.parent

@unittest.skipUnless((ROOT/'build_workspace.py').exists(),'builder-only test')
class BuilderTests(unittest.TestCase):
    def setUp(self):
        spec=importlib.util.spec_from_file_location('builder',ROOT/'build_workspace.py')
        self.b=importlib.util.module_from_spec(spec);spec.loader.exec_module(self.b)
    def test_strict_replacement(self):
        with self.assertRaises(RuntimeError): self.b.replace_once('xxx','x','y')
        with self.assertRaises(RuntimeError): self.b.replace_once('abc','z','y')
        self.assertEqual(self.b.replace_once('abc','b','B'),'aBc')
    def test_archive(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td); repo=p/'repo';repo.mkdir();dest=p/'dest';dest.mkdir()
            subprocess.run(['git','init','-q',str(repo)],check=True)
            (repo/'file.txt').write_text('upstream fixture')
            subprocess.run(['git','-C',str(repo),'add','.'],check=True)
            subprocess.run(['git','-C',str(repo),'-c','user.name=Fixture','-c','user.email=fixture@example.invalid','commit','-qm','fixture'],check=True)
            self.b.extract(repo,'HEAD',dest,['file.txt'])
            self.assertEqual((dest/'file.txt').read_text(),'upstream fixture')
            self.assertFalse((dest/'.git').exists())
    def test_patch(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);root=p/'src/solvent';root.mkdir(parents=True)
            (root/'setup.py').write_text("setup(entry_points={'console_scripts': [\n            'ridgeback_drive = solvent.nav.ridgeback_drive_node:main',\n        ]})\n")
            (root/'package.xml').write_text('<package>\n  <export></export>\n</package>\n')
            scripts=p/'isaac_sim/scripts';scripts.mkdir(parents=True)
            (scripts/'clean_floor_demo.py').write_text('class Demo:\n    def __init__(self, spill=None):\n        self.params = plan_lib.CleanParams(\n            cart_speed_mps=0.22,\n        )\n        self.plan = plan_lib.plan_cleaning(self.model, self.params)\n        self._make_puddle()\n    def tick(self):\n        if True:\n            self._suck(tool_planned, dt)\n')
            self.b.patch_workspace(p)
            s=(scripts/'clean_floor_demo.py').read_text()
            self.assertIn('start_q=start_q',s);self.assertIn('if self.spill is None:',s)
            self.assertIn('phase1_b = solvent.phase1_b.ros_node:main',(root/'setup.py').read_text())
            self.assertTrue((p/'docs/upstream_reference/clean_floor_demo_ryu.py').exists())
            for entry in ('phase1_b_nav = solvent.phase1_b.action_servers:nav_main','phase1_b_clean = solvent.phase1_b.action_servers:clean_main','phase1_b_gate = solvent.phase1_b.control_gate:main','phase1_b_tf_check = solvent.phase1_b.tf_check:main'):
                self.assertIn(entry,(root/'setup.py').read_text())
            for action in ('SpillNavigation','CleanSpill'):
                self.assertTrue((p/f'src/solvent_interfaces/action/{action}.action').exists())
if __name__=='__main__':unittest.main()
