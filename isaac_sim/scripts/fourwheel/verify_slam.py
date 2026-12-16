#!/usr/bin/env python3
"""Verify diagnostic scope; never promote to driving or traffic authorization."""
import json
import sys
from pathlib import Path

def main():
    root=Path(sys.argv[1]);errors=[];data={}
    for k in ('sim','ros'):
        try:data[k]=json.loads((root/k/'summary.json').read_text())
        except Exception as exc:errors.append(f'{k}: {exc}')
    s=data.get('sim',{});r=data.get('ros',{})
    checks={'sim_complete':s.get('status')=='STATIONARY_SENSOR_TEST_COMPLETE','ros_complete':r.get('status')=='SLAM_STATIONARY_DIAGNOSTIC_COMPLETE','source_unchanged':s.get('source_hashes_unchanged') is True,'sensor_valid':s.get('sensor_samples',0)>100 and s.get('invalid_sensor_samples')==0,'ros_checks':bool(r.get('checks')) and all(v is True for v in r['checks'].values()),'no_motion_or_traffic':all(d.get('motion_requested') is False and d.get('traffic_permission') is False for d in (s,r)),'exits_ok':all((root/(k+'.exitcode')).is_file() and (root/(k+'.exitcode')).read_text().strip()=='0' for k in ('sim','ros'))}
    checks['writer_evidence_verified']=all(r.get(k,{}).get('pass') is True for k in ('tf_writer_audit','tf_writer_audit_final')) and (root/'ros/tf_writer_evidence.tsv').is_file()
    checks['tool_isolation_verified']=set(s.get('isolated_tool_prims',[]))=={'/World/mop','/World/wet_extractor'} and s.get('tool_integration_verified') is False
    result={'status':'PASS_STATIONARY_SLAM_DIAGNOSTIC_ONLY' if all(checks.values()) and not errors else 'FAIL','checks':checks,'errors':errors,'map_alignment_recalibrated':False,'p01_independent_landmarks_verified':False,'traffic_permission':False,'physical_navigation_verified':False,'slam_mapping_verified':False,'tool_integration_verified':False,'diagnostic_scope':'master_stationary_slam_without_cleaning_tools'}
    try:
        result['last_sim_progress'] = json.loads((root/'sim/progress.json').read_text()).get('last_completed_step')
    except (OSError, ValueError):
        result['last_sim_progress'] = None
    (root/'verdict.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));return 0 if result['status']=='PASS_STATIONARY_SLAM_DIAGNOSTIC_ONLY' else 1
if __name__=='__main__':raise SystemExit(main())
