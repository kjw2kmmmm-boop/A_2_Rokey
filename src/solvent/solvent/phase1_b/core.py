"""Pure scenario contracts. No ROS dependencies, no automatic physical motion."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Region:
    xmin: float
    ymin: float
    xmax: float
    ymax: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.xmin,self.ymin,self.xmax,self.ymax)) or self.xmin>=self.xmax or self.ymin>=self.ymax:
            raise ValueError('invalid region')

    @property
    def center(self):
        return ((self.xmin+self.xmax)/2,(self.ymin+self.ymax)/2)

    def disk(self, padding):
        if padding<0 or not math.isfinite(padding): raise ValueError('invalid uncertainty')
        return (*self.center, math.hypot(self.xmax-self.xmin,self.ymax-self.ymin)/2+padding)

    def as_list(self): return [self.xmin,self.ymin,self.xmax,self.ymax]


def bounds(regions):
    if not regions: raise ValueError('no region')
    return Region(min(r.xmin for r in regions),min(r.ymin for r in regions),max(r.xmax for r in regions),max(r.ymax for r in regions))


def base_bounds(regions,pose):
    bounds(regions)
    x,y,yaw=pose
    if not all(math.isfinite(v) for v in pose): raise ValueError("invalid base pose")
    c,s=math.cos(yaw),math.sin(yaw)
    pts=[(c*(px-x)+s*(py-y),-s*(px-x)+c*(py-y)) for r in regions for px in (r.xmin,r.xmax) for py in (r.ymin,r.ymax)]
    return Region(min(p[0] for p in pts),min(p[1] for p in pts),max(p[0] for p in pts),max(p[1] for p in pts))


def run_scenario(io,regions,incident):
    """Only success-path order; any operation failure stops the chain. No post-clean check."""
    def step(name,fn,*args):
        io.check(); io.state(name); result=fn(*args); io.check(); return result
    step('INITIAL_SAFE',io.arm,'home',regions)
    step('APPROACH',io.nav,'approach',regions)
    step('LOOK_DOWN',io.arm,'look',regions)
    refined=step('DETECT_FINE',io.detect,regions)
    bounds(refined)
    step('TRAVEL_POSE',io.arm,'home',refined)
    pose=step('ADJUST',io.nav,'adjust',refined)
    step('CLEANING',io.clean,refined,pose,incident)
    io.state('CLEANING_FINISHED_ASSUMED_REMOVED')
    step('RETURN_SAFE',io.arm,'home',refined)
    io.state('COMPLETED')
