#!/usr/bin/env python3
"""Evaluate isolated plan motion, retain strict baseline metrics separately."""
import json
import math
import sys
from pathlib import Path

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def truth_metrics(rows, goals):
    metrics=[]
    if len(goals)!=2 or not rows:return metrics
    for g in goals:
        # Native simulator clock, same clock used in ROS packets.
        a=min(rows,key=lambda x:abs(x['stamp']-g['start_t']))
        b=min(rows,key=lambda x:abs(x['stamp']-g['end_t']))
        if max(abs(a['stamp']-g['start_t']),abs(b['stamp']-g['end_t']))>.05 or b['stamp']<=a['stamp']:
            raise ValueError('Missing matching truth samples')
        dx=b['truth_x']-a['truth_x'];dy=b['truth_y']-a['truth_y']
        h=a['truth_yaw'];forward=dx*math.cos(h)+dy*math.sin(h)
        lateral=-dx*math.sin(h)+dy*math.cos(h)
        yaw=wrap(b['truth_yaw']-h)
        peak=max(math.hypot(r['truth_x']-a['truth_x'],r['truth_y']-a['truth_y']) for r in rows if a['stamp']<=r['stamp']<=b['stamp'])
        final=math.hypot(dx,dy)
        if g['mode']=='straight':
            error=abs(forward-g['target'])
            diagnostic=error<=.04 and abs(lateral)<=.03 and abs(yaw)<=math.radians(2)
            strict=error<=.01 and abs(lateral)<=.01 and abs(yaw)<=math.radians(.5)
        elif g['mode']=='pivot':
            error=abs(wrap(yaw-g['target']))
            diagnostic=error<=math.radians(2) and peak<=.05 and final<=.03
            strict=error<=math.radians(1) and peak<=.03 and final<=.02
        else:raise ValueError('Unexpected goal mode')
        metrics.append(dict(mode=g['mode'],target=g['target'],forward_m=forward,lateral_m=lateral,yaw_rad=yaw,
            error=error,peak_center_displacement_m=peak,final_center_displacement_m=final,
            final_stop_ready=b['stop_ready'],diagnostic_pass=diagnostic and b['stop_ready'],strict_pass=strict and b['stop_ready']))
    return metrics

def main():
    root=Path(sys.argv[1]);errors=[];data={}
    for k in ('sim','ros'):
        try:data[k]=json.loads((root/k/'summary.json').read_text())
        except Exception as exc:errors.append(f'{k}: {exc}')
    s=data.get('sim',{});r=data.get('ros',{})
    checks={'sim_complete':s.get('status')=='PLAN_MOTION_TEST_COMPLETE',
            'ros_complete':r.get('status')=='PLAN_MOTION_DIAGNOSTIC_COMPLETE',
            'source_unchanged':s.get('source_hashes_unchanged') is True,
            'sensor_valid':s.get('sensor_samples',0)>100 and s.get('invalid_sensor_samples')==0,
            'ros_checks':bool(r.get('checks')) and all(v is True for v in r['checks'].values()),
            'motion_and_no_traffic':all(d.get('motion_requested') is True and d.get('traffic_permission') is False for d in (s,r)),
            'exits_ok':all((root/(k+'.exitcode')).is_file() and (root/(k+'.exitcode')).read_text().strip()=='0' for k in ('sim','ros')),
            'writer_evidence_verified':all(r.get(k,{}).get('pass') is True for k in ('tf_writer_audit','tf_writer_audit_final')) and (root/'ros/tf_writer_evidence.tsv').is_file(),
            'tool_isolation_verified':set(s.get('isolated_tool_prims',[]))=={'/World/mop','/World/wet_extractor'} and s.get('tool_integration_verified') is False}
    metrics=[]
    try:
        rows=[json.loads(line) for line in (root/'sim/motion_trace.jsonl').read_text().splitlines()]
        metrics=truth_metrics(rows,r.get('goal_records',[]))
        checks['truth_motion_pass']=len(metrics)==2 and all(m['diagnostic_pass'] for m in metrics)
        checks['no_curves']=bool(rows) and all(not(abs(x['cmd_v'])>1e-6 and abs(x['cmd_w'])>1e-6) for x in rows)
        starts=s.get('motion_starts',[])
        checks['stop_interlock']=len(starts)>=2 and {x['mode'] for x in starts}=={'straight','pivot'} and all(x['prior_dwell_s']>=1.-1e-9 for x in starts) and s.get('final_stop_dwell_s',0)>=1.-1e-9
        checks['nonzero_wheel_motion']=any(abs(x['cmd_v'])>1e-6 for x in rows) and any(abs(x['cmd_w'])>1e-6 for x in rows)
    except Exception as exc:
        errors.append('truth/stop evidence: '+repr(exc))
        checks['truth_motion_pass']=False
    checks['helper_scope_verified']=isinstance(s.get('forklift_helper_isolation'),dict) and s['forklift_helper_isolation'].get('map_modified') is False and s['forklift_helper_isolation'].get('scan_filtered') is False and (not s['forklift_helper_isolation'].get('requested') or s['forklift_helper_isolation'].get('applied') is True) and (root/'sim/collision_inventory.json').is_file()
    checks['live_clearance_evidence']=(root/'ros/clearance_trace.jsonl').is_file() and (root/'ros/clearance_trace.jsonl').stat().st_size>0 and 'initial_clearance' in r and 'final_clearance' in r
    ok=all(checks.values()) and not errors
    result={'status':'PASS_ISOLATED_PLAN_MOTION_DIAGNOSTIC' if ok else 'FAIL_OR_HOLD',
            'checks':checks,'errors':errors,'truth_metrics':metrics,'strict_motion_pass':len(metrics)==2 and all(m['strict_pass'] for m in metrics),
            'map_alignment_recalibrated':False,'p01_independent_landmarks_verified':False,
            'traffic_permission':False,'physical_navigation_verified':ok,'general_path_execution_verified':False,
            'operating_footprint_approved':False,'slam_mapping_verified':False,'tool_integration_verified':False,
            'diagnostic_scope':'single straight Nav2 plan + final pivot; no other robot, no tools'}
    (root/'verdict.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2));return 0 if ok else 1
if __name__=='__main__':raise SystemExit(main())
