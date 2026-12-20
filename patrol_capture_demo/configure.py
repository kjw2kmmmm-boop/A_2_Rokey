"""Generate capture-only Nav2 settings and RViz presets from the original config."""
import argparse
import copy
from pathlib import Path
import yaml
from play_config import PHYSICAL_CMD_TOPIC

VIEWS = ('slam','amcl','planner','costmap','patrol')
STATUS = '/patrol_capture/status'
WAYPOINTS = '/patrol_capture/waypoints'
ACTUAL = '/patrol_capture/actual_path'
TARGET = '/patrol_capture/target'


def nav_params(source, initial, speed, mode, marker_lifetime, *, four_wheel=False):
    """Create temporary settings; keep original planner/controller/critics."""
    p = copy.deepcopy(source)
    if mode == 'navigation':
        p['amcl']['ros__parameters'].update(
            set_initial_pose=True,
            initial_pose=dict(zip(('x','y','yaw'), initial), z=0.0))
    p['bt_navigator']['ros__parameters']['default_server_timeout'] = 1000
    follow = p['controller_server']['ros__parameters']['FollowPath']
    follow.update(min_vel_x=-speed, max_vel_x=speed, min_vel_y=-speed,
                  max_vel_y=speed, max_speed_xy=speed,
                  publish_evaluation=True, publish_local_plan=True,
                  publish_trajectories=True, marker_lifetime=marker_lifetime)
    smoother = p['velocity_smoother']['ros__parameters']
    smoother['max_velocity'][:2] = [speed]*2
    smoother['min_velocity'][:2] = [-speed]*2
    if four_wheel:
        # Skid-steer cannot strafe; retain the original map, footprint, critics
        # and goal tolerances. Only the speed envelope and timeout change.
        if mode != 'navigation':
            raise ValueError('Four-wheel capture is navigation-only')
        speed = min(speed, .05)
        p['amcl']['ros__parameters']['robot_model_type'] = 'nav2_amcl::DifferentialMotionModel'
        p['amcl']['ros__parameters']['update_min_a'] = .04
        follow.update(min_vel_x=-speed,max_vel_x=speed,min_vel_y=0.,max_vel_y=0.,
                      vy_samples=1,max_speed_xy=speed,max_vel_theta=.04,
                      acc_lim_x=.05,decel_lim_x=-.05,
                      acc_lim_theta=.15,decel_lim_theta=-.15)
        smoother.update(max_velocity=[speed,0.,.04],min_velocity=[-speed,0.,-.04],
                        max_accel=[.05,.5,.15],max_decel=[-.05,-.5,-.15])
        p['controller_server']['ros__parameters']['progress_checker']['movement_time_allowance']=120.
        p['behavior_server']['ros__parameters'].update(max_rotational_vel=.04,min_rotational_vel=.025,rotational_acc_lim=.15)
        p['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] = PHYSICAL_CMD_TOPIC
    return p


def rviz_params(source, view):
    """Produce a clean preset while retaining the upstream RViz classes."""
    if view not in VIEWS:
        raise ValueError(f'Unknown view: {view}')
    p = copy.deepcopy(source)
    manager = p['Visualization Manager']
    displays = manager['Displays']
    # Use topic identity, not display indices, when configuring nested groups.
    rules = {
        '/map': True, '/scan_corrected': view in ('slam','amcl','costmap'),
        '/particle_cloud': view == 'amcl',
        '/global_costmap/costmap': view in ('planner','costmap'),
        '/local_costmap/costmap': view in ('planner','costmap'),
        '/downsampled_costmap': False, '/plan': view in ('planner','costmap'),
        '/local_plan': view in ('planner','costmap'), '/marker': view == 'planner',
        '/global_costmap/published_footprint': False,
        '/local_costmap/published_footprint': True, '/waypoints': False,
    }

    def visit(d):
        topic = d.get('Topic', {}).get('Value')
        if topic in rules:
            d['Enabled'] = d['Value'] = rules[topic]
        if topic in ('/global_costmap/costmap','/local_costmap/costmap'):
            d['Alpha'] = 0.45 if topic.startswith('/global') else 0.40
        if topic == '/plan':
            d.update(Color='255; 165; 0', Alpha=1, **{'Line Width':0.055})
        if topic == '/local_plan':
            d.update(Color='15; 85; 255', Alpha=1, **{'Line Width':0.050})
        if d.get('Name') == 'Grid':
            d.update(Enabled=False, Value=False)
        if d.get('Name') == 'TF':
            d.update(Enabled=False, Value=False)
        if d.get('Name') == 'RobotModel':
            d.update(Enabled=False, Value=False)
        for child in d.get('Displays', []):
            visit(child)
    for d in displays:
        visit(d)
    def topic(name):
        return {'Value':name,'Depth':1,'History Policy':'Keep Last',
                'Durability Policy':'Transient Local','Reliability Policy':'Reliable'}
    displays.append({'Class':'rviz_default_plugins/MarkerArray',
        'Name':'Patrol waypoint states and target arrows','Topic':topic(WAYPOINTS),
        'Enabled':view=='patrol','Value':view=='patrol'})
    displays.append({'Class':'rviz_default_plugins/Path','Name':'Actual map estimate trail (TF)',
        'Topic':topic(ACTUAL),'Enabled':view in ('slam','patrol'),'Value':view in ('slam','patrol'),
        'Alpha':1,'Color':'0; 185; 255','Line Style':'Billboards','Line Width':0.055,
        'Pose Style':'None','Buffer Length':1,'Offset':{'X':0,'Y':0,'Z':0.12}})
    current = manager['Views']['Current']
    current.update(X=0.0 if view=='slam' else 5.8, Y=0.0 if view=='slam' else 3.5,
                   Angle=0.0, Scale=65.0)
    manager['Global Options']['Fixed Frame'] = 'map'
    return p


def generate_presets(repo, destination):
    """Build all five reusable RViz files."""
    base = yaml.safe_load((repo/'rviz/ridgeback_navigation.rviz').read_text())
    destination.mkdir(parents=True,exist_ok=True)
    for view in VIEWS:
        (destination/f'{view}.rviz').write_text(
            yaml.safe_dump(rviz_params(base,view),sort_keys=False),encoding='utf-8')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--repo',type=Path,required=True)
    ap.add_argument('--out',type=Path,default=Path(__file__).parent/'rviz')
    a = ap.parse_args()
    generate_presets(a.repo.resolve(),a.out)

