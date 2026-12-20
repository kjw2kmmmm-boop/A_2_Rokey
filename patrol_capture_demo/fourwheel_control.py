"""Sensor-only skid-steer command law for the isolated simulation demo."""
from collections import deque
import math

RADIUS=.0759
TRACK=.551
WHEEL_LIMIT=1.452
MAX_LINEAR=.05
MAX_YAW=.04
COMMON_BIAS=.003
WHEELS=('front_left','front_right','rear_left','rear_right')

def clip(x,lo,hi):
    return max(lo,min(hi,x))

def ff(w):
    # Mirror average of audited left/right pivot calibration curves.
    def interpolate(x, a, b):
        return .15*x/a if x<=a else .15+.15*clip((x-a)/(b-a),0.,1.)
    return (interpolate(w,.02545,.08442)+interpolate(w,.02568,.09390))/2

class Drive:
    def __init__(self):
        self.reset()
    def reset(self):
        self.v=self.yaw_ref=self.common=self.filtered_rate=0.
        self.window=deque([0.]*60,maxlen=60)
    def step(self,vx,vy,wz,gyro,dt):
        if not all(map(math.isfinite,(vx,vy,wz,gyro,dt))) or not 0<dt<=.025:
            self.reset()
            return [0.]*4
        # Do not silently interpret a holonomic command as forward motion.
        if abs(vy)>1e-4 or (abs(vx)<1e-8 and abs(wz)<1e-8):
            self.reset()
            return [0.]*4
        vx=clip(vx,-MAX_LINEAR,MAX_LINEAR);wz=clip(wz,-MAX_YAW,MAX_YAW)
        self.v+=clip(vx-self.v,-.05*dt,.05*dt)
        self.filtered_rate+=dt/(.12+dt)*(gyro-self.filtered_rate)
        sign=1 if wz>=0 else -1
        request=sign*clip(ff(abs(wz))+1.2*(abs(wz)-sign*self.filtered_rate),0.,.30) if wz else 0.
        self.yaw_ref+=clip(request-self.yaw_ref,-.15*dt,.15*dt)
        self.window.append(self.yaw_ref)
        nominal=math.fsum(self.window)/len(self.window)
        diff=nominal*TRACK/(2*RADIUS)
        # Common feedforward only near a pivot; no pose/GT input. If Nav2
        # commands zero rotation or a stop, bias must not propel the base.
        fade=clip(1.-abs(vx)/.01,0.,1.)
        bound=max(0.,min(.5*abs(diff)*RADIUS,(WHEEL_LIMIT-abs(diff))*RADIUS))
        desired=min(COMMON_BIAS*min(1.,abs(nominal)/.15)*fade,bound) if wz else 0.
        self.common=clip(self.common+clip(desired-self.common,-.04*dt,.04*dt),0.,bound)
        if not wz:self.common=0.
        common=(self.v+self.common)/RADIUS
        targets=[common-diff,common+diff]*2
        scale=max(1.,max(map(abs,targets))/WHEEL_LIMIT)
        return [t/scale for t in targets]
