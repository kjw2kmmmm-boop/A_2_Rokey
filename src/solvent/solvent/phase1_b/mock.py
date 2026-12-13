"""Run a clearly labelled pure Python scenario without Isaac/ROS."""
from .core import Region,run_scenario
class Mock:
    def check(self): pass
    def state(self,s): print('[MOCK]',s)
    def nav(self,op,regions): return (2.12,2.0,0.)
    def arm(self,op,regions): pass
    def detect(self,regions): return [Region(2.97,1.97,3.03,2.03)]
    def clean(self,regions,pose,incident): pass
if __name__=='__main__': run_scenario(Mock(),[Region(2.95,1.95,3.05,2.05)],'mock-1')
