"""Sensor-only relative goal sequencer. No Isaac or ROS dependency."""
import math
from v0602b_policy import DWELL_S, motion_key

GOALS=(("straight",.5),("pivot",math.pi/2))
def angle(x): return math.atan2(math.sin(x),math.cos(x))
def pose(s): return tuple(float(s[k]) for k in ("x","y","yaw"))
def relative(a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    return dx*math.cos(a[2])+dy*math.sin(a[2]), -dx*math.sin(a[2])+dy*math.cos(a[2]), angle(b[2]-a[2])

class Goals:
    def __init__(self):
        self.i=0; self.phase="WAIT"; self.origin=None; self.start_t=None
        self.stop_t=None; self.attempt=0; self.records=[]; self.done=False
        self.active_seen=False; self.first_t=None; self.attempt_sign=0
        self.drive_target=None; self.map_corrections=[]
    def tick(self,s, map_evidence=None, route=None):
        t=float(s["t"]); p=pose(s)
        if not all(map(math.isfinite,(t,*p,float(s["vx"]),float(s["wz"])))): raise RuntimeError("nonfinite state")
        if self.first_t is None: self.first_t=t
        if self.done: return 0.,0.
        if self.i>=len(GOALS): raise RuntimeError("invalid goal index")
        mode,target=GOALS[self.i]
        if self.phase=="WAIT":
            if not s.get("stop_ready"):
                if t-self.first_t>10: raise RuntimeError("initial stop timeout")
                return 0.,0.
            self.origin=p; self.start_t=t; self.attempt=0; self.phase="DRIVE"
            self.drive_target=target; self.map_corrections=[]
            self.active_seen=False; self.attempt_sign=1 if target>0 else -1
        if t-self.start_t> (65 if mode=="straight" else 80): raise RuntimeError("goal timeout")
        f,l,h=relative(self.origin,p); achieved=f if mode=="straight" else h
        err=self.drive_target-achieved
        if mode=="straight" and (abs(l)>.04 or abs(h)>math.radians(4)): raise RuntimeError("straight lateral/yaw guard")
        if self.phase=="STOP":
            if not s.get("stop_ready") or t-self.stop_t<1.1: return 0.,0.
            tol=.008 if mode=="straight" else math.radians(.75)
            ok=abs(err)<=tol
            if route is not None:
                # Only a fresh scan-time TF acquired AFTER the physical zero dwell.
                physical_dwell=float(s.get('stop_dwell_s',1.1))
                if map_evidence is None or map_evidence['stamp_ns']/1e9 < max(self.stop_t+1.1,t-physical_dwell+1.0)-1e-6 or map_evidence['stamp_ns']/1e9>t+.1:
                    return 0.,0.
                mx,my=map_evidence['position_xy_m']; mh=map_evidence['map_yaw_rad']
                gx,gy=route['goal_xy_m']; sh=route['goal_yaw_rad']-math.pi/2
                if not all(map(math.isfinite,(mx,my,mh,gx,gy,sh))): raise RuntimeError('nonfinite map correction')
                ex,ey=gx-mx,gy-my
                longitudinal=ex*math.cos(sh)+ey*math.sin(sh)
                lateral=-ex*math.sin(sh)+ey*math.cos(sh)
                if mode=='straight':
                    if abs(lateral)>.03 or abs(angle(mh-sh))>math.radians(2):raise RuntimeError('map correction lateral/heading guard')
                    residual=longitudinal; map_tol=.012; limit=.06
                else:
                    residual=angle(route['goal_yaw_rad']-mh);map_tol=math.radians(.75);limit=math.radians(8)
                ok=abs(residual)<=map_tol
                if not ok:
                    if self.attempt>=2 or abs(residual)>limit or sum(abs(x['residual']) for x in self.map_corrections)+abs(residual)>limit:
                        raise RuntimeError('bounded map correction exhausted')
                    self.map_corrections.append({'stamp_ns':map_evidence['stamp_ns'],'residual':residual,'map_xy':[mx,my],'map_yaw':mh})
                    self.drive_target=achieved+residual
                    err=residual
            if not ok and self.attempt<(2 if route is not None else 1) and (route is not None or abs(err)<(.04 if mode=="straight" else math.radians(6))):
                self.attempt+=1; self.phase="DRIVE"; self.active_seen=False
                self.attempt_sign=1 if err>0 else -1
            else:
                self.records.append({"index":self.i+1,"mode":mode,"target":target,"estimated_achieved":achieved,
                    "estimated_error":target-achieved,"estimated_lateral":l,"estimated_yaw":h,"start_t":self.start_t,
                    "end_t":t,"corrections":self.attempt,"sensor_pass":abs(target-achieved)<=tol,
                    "map_settled_pass":ok if route is not None else None,"goal_pass":ok,"map_corrections":list(self.map_corrections)})
                if not ok: raise RuntimeError("settled goal outside tolerance")
                self.i+=1; self.phase="WAIT"; self.first_t=t
                if self.i==len(GOALS): self.done=True
                return 0.,0.
        # Never change direction without a new confirmed zero dwell.
        if not s.get("stop_ready"): self.active_seen=True
        brake=(max(.002,min(.006,abs(float(s["vx"]))*0.1)) if mode=="straight"
               else max(math.radians(.30),min(math.radians(1.4),abs(float(s["wz"]))*0.5)))
        # On a correction use a smaller speed cap, but keep a viable pivot floor.
        if self.attempt and mode=="pivot": brake=min(brake,math.radians(.30))
        if self.attempt_sign*err<=brake:
            self.phase="STOP"; self.stop_t=t
            return 0.,0.
        if mode=="straight":
            v=self.attempt_sign*min(.035 if self.attempt else .05,max(.012,math.sqrt(2*.04*max(0.,abs(err)-brake))))
            w=0.
        else:
            v=0.; w=self.attempt_sign*min(.045 if self.attempt else .07,max(.035,.7*abs(err)))
        motion_key(v,w)
        return v,w
