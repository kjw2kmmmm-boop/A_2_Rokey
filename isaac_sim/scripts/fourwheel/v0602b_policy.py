"""Stop-turn safety policy, reused from verified V0602ar1."""
import math

DWELL_S=1.0
STOP_V=0.005
STOP_W=0.01
WHEEL_STOP=0.005/0.0759
NAMES=('front_left','front_right','rear_left','rear_right')

def motion_key(v,w):
    if not all(map(math.isfinite,(v,w))) or abs(v)>.100001 or abs(w)>.070001 or (abs(v)>1e-6 and abs(w)>1e-6):
        raise ValueError('Unsupported or nonfinite Twist; only straight or pivot allowed')
    if abs(w)>1e-6: return ('pivot', 1 if w>0 else -1)
    if abs(v)>1e-6: return ('straight', 1 if v>0 else -1)
    return None

def stationary(row,targets):
    vals=[float(row[k]) for k in ('vx','vy','wz')]+[float(row[n+'_qd_rad_s']) for n in NAMES]+list(map(float,targets))
    return (len(targets)==4 and all(map(math.isfinite,vals)) and math.hypot(*vals[:2])<=STOP_V
            and abs(vals[2])<=STOP_W and max(map(abs,vals[3:7]))<=WHEEL_STOP
            and max(map(abs,vals[7:]))<=1e-8)

class StopGate:
    def __init__(self):
        self.active=None; self.stopping=True; self.dwell=0.; self.starts=[]
    def step(self,key,settled,dt,t):
        if key is None:
            self.stopping=True
            self.dwell=self.dwell+dt if settled else 0.
            return False
        if self.stopping or key!=self.active:
            if not self.stopping or self.dwell+1e-9<DWELL_S or not settled:
                raise RuntimeError('New motion without continuous 1 s zero-command stationary dwell')
            self.starts.append({'t':t,'mode':key[0],'sign':key[1],'prior_dwell_s':self.dwell})
            self.active=key; self.stopping=False; self.dwell=0.
            return True
        self.dwell=0.
        return False

END_S=150.0
