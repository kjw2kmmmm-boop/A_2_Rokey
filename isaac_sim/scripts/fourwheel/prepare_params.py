#!/usr/bin/env python3
"""Copy team Nav2 settings into a diagnostic-only local YAML; no repo edit."""
import argparse
import subprocess
from pathlib import Path
import yaml

def main():
    p=argparse.ArgumentParser();p.add_argument('--repo',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    rel='src/solvent/config/ridgeback_nav2_spill_test.yaml'
    observed=subprocess.check_output(['git','-C',str(a.repo),'hash-object',rel],text=True).strip()
    if observed!='ad3617e871f2bf6f5a07289c0e873bd034db8bcc':raise RuntimeError('Nav2 source config changed')
    params=yaml.safe_load((a.repo/rel).read_text())
    # Reuse existing map, topics, likelihood model and planner. Initial pose, drive model and diagnostic resampling differ.
    params['amcl']['ros__parameters'].update(set_initial_pose=True,initial_pose={'x':1.,'y':6.,'z':0.,'yaw':0.},robot_model_type='nav2_amcl::DifferentialMotionModel',resample_interval=1)
    params['map_server']['ros__parameters']['yaml_filename']=str((a.repo/'maps/solvent_facility/solvent_facility_v2.yaml').resolve())
    keep=('amcl','amcl_map_client','amcl_rclcpp_node','map_server','planner_server','planner_server_rclcpp_node','global_costmap','global_costmap_client','global_costmap_rclcpp_node')
    a.out.write_text(yaml.safe_dump({k:v for k,v in params.items() if k in keep},sort_keys=False))
if __name__=='__main__':main()
