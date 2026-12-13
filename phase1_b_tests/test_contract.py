import unittest,math,sys
from pathlib import Path
root=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(root/'overlay/src/solvent' if (root/'overlay').exists() else root/'src/solvent'))
from solvent.phase1_b.contract import Lease
from solvent.phase1_b.core import Region,base_bounds

class ContractTests(unittest.TestCase):
    def test_exclusive(self):
        l=Lease(); self.assertTrue(l.accept('a','ARM',0)); self.assertTrue(l.allowed('ARM',.1)); self.assertFalse(l.allowed('NAV',.1)); self.assertFalse(l.allowed('CLEAN',.1))
    def test_idle_transition(self):
        l=Lease(); l.accept('a','ARM',0); l.accept('a','IDLE',.2); self.assertTrue(l.accept('a','NAV',.3)); self.assertTrue(l.allowed('NAV',.4)); self.assertFalse(l.allowed('ARM',.4))
    def test_direct_handoff_fault(self):
        l=Lease(); l.accept('a','NAV',0); self.assertFalse(l.accept('a','CLEAN',.1)); self.assertTrue(l.fault); self.assertFalse(l.accept('a','IDLE',.2)); self.assertFalse(l.allowed('NAV',.2))
    def test_heartbeat_expiry(self):
        l=Lease(); l.accept('a','CLEAN',0); self.assertFalse(l.allowed('CLEAN',1.1)); self.assertTrue(l.fault); self.assertFalse(l.accept('a','CLEAN',1.2))
    def test_foreign_session(self):
        l=Lease(); l.accept('a','ARM',0); self.assertFalse(l.accept('b','IDLE',.1)); self.assertTrue(l.allowed('ARM',.2))
    def test_refined_map_to_final_base(self):
        box=base_bounds([Region(2.97,1.97,3.03,2.03)],(2.12,2.,0.)); self.assertAlmostEqual(box.center[0],.88); self.assertAlmostEqual(box.center[1],0.)
    def test_nav_nominal_bound(self):
        # Preserved upstream disk clearance with 10 mm observation padding.
        small=Region(-.03,-.03,.03,.03).disk(.01)[2]
        large=Region(-.075,-.075,.075,.075).disk(.01)[2]
        self.assertLess(.68+.10+.025+small,.88); self.assertGreater(.68+.10+.025+large,.88)
    def test_nonfinite_pose(self):
        with self.assertRaises(ValueError): base_bounds([Region(0,0,1,1)],(math.nan,0,0))
