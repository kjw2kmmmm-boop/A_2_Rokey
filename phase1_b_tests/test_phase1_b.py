import math
from pathlib import Path
import sys
import unittest
ROOT=Path(__file__).resolve().parent.parent
source=ROOT/'overlay/src/solvent' if (ROOT/'overlay').exists() else ROOT/'src/solvent'
sys.path.insert(0,str(source))
from solvent.phase1_b.core import Region,bounds,base_bounds,run_scenario

class Fake:
    def __init__(self,fail=None): self.calls=[]; self.fail=fail
    def check(self): pass
    def state(self,s): self.calls.append(s)
    def nav(self,op,r):
        self.calls.append(('nav',op,r))
        if self.fail==op: raise RuntimeError('nav failed')
        return (2.12,2.,0.)
    def arm(self,op,r): self.calls.append(('arm',op,r))
    def detect(self,r):
        self.calls.append(('detect',r))
        if self.fail=='detect': raise RuntimeError('vision failed')
        return [Region(2.97,1.97,3.03,2.03)]
    def clean(self,r,p,i):
        self.calls.append(('clean',r,p,i))
        if self.fail=='clean': raise RuntimeError('clean failed')

class Tests(unittest.TestCase):
    def setUp(self): self.rr=[Region(2.95,1.95,3.05,2.05)]
    def test_sequence(self):
        f=Fake();run_scenario(f,self.rr,'x')
        self.assertEqual([x for x in f.calls if isinstance(x,str)],['INITIAL_SAFE','APPROACH','LOOK_DOWN','DETECT_FINE','TRAVEL_POSE','ADJUST','CLEANING','CLEANING_FINISHED_ASSUMED_REMOVED','RETURN_SAFE','COMPLETED'])
    def test_precision(self):
        f=Fake();run_scenario(f,self.rr,'x'); nav=[x for x in f.calls if isinstance(x,tuple) and x[0]=='nav']; self.assertEqual(nav[0][2],self.rr); self.assertEqual(nav[1][2],[Region(2.97,1.97,3.03,2.03)])
    def test_no_post_inspection(self):
        f=Fake();run_scenario(f,self.rr,'x');self.assertEqual(sum(isinstance(x,tuple) and x[0]=='detect' for x in f.calls),1)
    def test_nav_failure(self):
        f=Fake('approach');
        with self.assertRaises(RuntimeError):run_scenario(f,self.rr,'x')
        self.assertNotIn('LOOK_DOWN',f.calls)
    def test_detection_failure(self):
        f=Fake('detect');
        with self.assertRaises(RuntimeError):run_scenario(f,self.rr,'x')
        self.assertNotIn('ADJUST',f.calls)
    def test_clean_failure(self):
        f=Fake('clean');
        with self.assertRaises(RuntimeError):run_scenario(f,self.rr,'x')
        self.assertNotIn('COMPLETED',f.calls);self.assertNotIn('RETURN_SAFE',f.calls)
    def test_rotation(self):
        r=base_bounds([Region(-.1,.8,.1,1.)],(0.,0.,math.pi/2));self.assertAlmostEqual(r.xmin,.8);self.assertAlmostEqual(r.xmax,1.);self.assertAlmostEqual(r.ymin,-.1);self.assertAlmostEqual(r.ymax,.1)
    def test_disk(self):
        x,y,r=Region(0,0,2,2).disk(.1);self.assertEqual((x,y),(1,1));self.assertAlmostEqual(r,math.sqrt(2)+.1)
    def test_invalid(self):
        with self.assertRaises(ValueError):Region(1,1,0,0)
        with self.assertRaises(ValueError):bounds([])
        with self.assertRaises(ValueError):Region(0,0,float('nan'),1)
    def test_union(self):
        self.assertEqual(bounds([Region(1,1,2,2),Region(0,2,3,4)]),Region(0,1,3,4))
if __name__=='__main__':unittest.main()
