"""Pure-logic smoke tests; no Isaac/ROS hardware proof."""
import math
from clearance import check_grid, straight_plan
from v0602b_policy import StopGate, motion_key
from v0602b_goals import GOALS, Goals
import json
from pathlib import Path

def main():
    assert straight_plan([(1.,6.),(1.25,6.),(1.75,6.)],(1.,6.),(1.75,6.),.025)
    assert not straight_plan([(1.,6.),(1.25,6.1),(1.75,6.)],(1.,6.),(1.75,6.),.025)
    assert not straight_plan([(1.,6.),(1.5,6.),(1.2,6.),(1.75,6.)],(1.,6.),(1.75,6.),.025)
    grid=[0]*10000
    args=(100,100,.05,(0.,0.,0.),(1.,2.),(1.75,2.),.75,lambda v:v<0 or v>=65)
    assert check_grid(grid,*args)[0]
    for value in (100,-1):
        grid[40*100+24]=value
        assert not check_grid(grid,*args)[0]
    grid[40*100+24]=0
    assert not check_grid(grid,100,100,.05,(0.,0.,0.),(.1,.1),(.2,.2),.75,lambda v:v<0 or v>=65)[0]
    # Regression from the archived V0603d occupancy grid: same occupied cell,
    # shorter route, unchanged sweep radius. This synthetic grid is not a live map.
    data=[0]*(259*160)
    data[127*259+60]=100
    geometry=(259,160,.05,(-.5,-.5,0.))
    blocked=lambda v:v<0 or v>=65
    assert not check_grid(data,*geometry,(1.,6.),(1.75,6.),.75,blocked)[0]
    assert check_grid(data,*geometry,(1.,6.),(1.5,6.),.75,blocked)[0]
    gate=StopGate()
    for _ in range(121):gate.step(None,True,1/120,0.)
    assert gate.step(('straight',1),True,1/120,1.1)
    try:gate.step(('pivot',1),False,1/120,1.2)
    except RuntimeError:pass
    else:raise AssertionError('unsafe mode transition')
    try:motion_key(.05,.07)
    except ValueError:pass
    else:raise AssertionError('curve allowed')
    cfg=json.loads((Path(__file__).parent/"trial_config.json").read_text())
    assert GOALS == (("straight",cfg["goal_distance_m"]),("pivot",cfg["goal_turn_rad"]))
    assert cfg["goal_distance_m"]==.5 and cfg["sweep_radius_m"]==.75
    g=Goals();x=y=h=v=w=t=0.;dwell=1.2;dt=.05
    for _ in range(3000):
        v,w=g.tick(dict(t=t,x=x,y=y,yaw=h,vx=v,wz=w,stop_ready=dwell>=1.))
        assert not(v and w)
        x+=v*math.cos(h)*dt;y+=v*math.sin(h)*dt;h+=w*dt;t+=dt
        dwell=dwell+dt if not(v or w) else 0.
        if g.done:break
    assert g.done and len(g.records)==2 and g.records[0]["target"]==.5 and abs(x-.5)<=.008
    # Idealized biased odometry: simulate actual undertravel and underrotation.
    g=Goals();x=y=h=mx=my=mh=v=w=t=0.;dwell=1.2;dt=.05
    route={'goal_xy_m':[.5,0.],'goal_yaw_rad':math.pi/2}
    for _ in range(5000):
        v,w=g.tick(dict(t=t,x=x,y=y,yaw=h,vx=v,wz=w,stop_ready=dwell>=1.),
                   {'stamp_ns':round(t*1e9),'position_xy_m':[mx,my],'map_yaw_rad':mh},route)
        assert not(v and w)
        x+=v*math.cos(h)*dt;y+=v*math.sin(h)*dt;h+=w*dt
        mx+=.95*v*math.cos(mh)*dt;my+=.95*v*math.sin(mh)*dt;mh+=.95*w*dt;t+=dt
        dwell=dwell+dt if not(v or w) else 0.
        if g.done:break
    assert g.done and all(z['map_settled_pass'] for z in g.records)
    assert all(z['map_corrections'] for z in g.records)
    assert abs(mx-.5)<=.012 and abs(mh-math.pi/2)<=math.radians(.75)
    # Stale scan cannot authorize a correction even with stop_ready.
    g=Goals();g.tick(dict(t=0.,x=0.,y=0.,yaw=0.,vx=0.,wz=0.,stop_ready=True))
    g.tick(dict(t=1.,x=.5,y=0.,yaw=0.,vx=0.,wz=0.,stop_ready=False))
    settled=dict(t=3.,x=.5,y=0.,yaw=0.,vx=0.,wz=0.,stop_ready=True,stop_dwell_s=1.2)
    assert g.tick(settled,{'stamp_ns':1_000_000_000,'position_xy_m':[.47,0.],'map_yaw_rad':0.},route)==(0.,0.)
    assert g.phase=='STOP' and g.attempt==0
    try:g.tick(settled,{'stamp_ns':3_000_000_000,'position_xy_m':[.3,0.],'map_yaw_rad':0.},route)
    except RuntimeError:pass
    else:raise AssertionError('oversized correction accepted')
    from stop_localization import settled_evidence
    ev={'stamp_ns':4_200_000_000,'position_xy_m':[.47,0.],'map_yaw_rad':0.}
    args=(ev,2_000_000_000,4_300_000_000,3_100_000_000,'map',(.47,0.,0.),(.01,.01,.01))
    assert settled_evidence(*args)['amcl_stamp_ns']==3_100_000_000
    assert settled_evidence(ev,3_100_000_000,*args[2:]) is None
    assert settled_evidence(ev,args[1],args[2],4_000_000_000,*args[4:]) is None
    assert settled_evidence(*args[:5],(.57,0.,0.),args[6]) is None
    assert settled_evidence(*args[:4],'odom',*args[5:]) is None
    assert settled_evidence(*args[:6],(float('nan'),0.,0.)) is None
    print('offline checks PASS; idealized biased model, stale and oversized correction rejection')
if __name__=='__main__':main()
