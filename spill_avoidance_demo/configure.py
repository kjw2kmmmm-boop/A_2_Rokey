"""Build disposable test-only Nav2 and RViz configs."""
import copy
from pathlib import Path
import yaml

CLOUD = '/spill_demo/obstacle_cloud'
LAYER = 'spill_demo_layer'


def nav_params(source, initial, speed):
    p = copy.deepcopy(source)
    p['amcl']['ros__parameters'].update(set_initial_pose=True, initial_pose=dict(
        zip(('x','y','yaw'), initial), z=0.0))
    p['bt_navigator']['ros__parameters']['default_server_timeout'] = 1000
    ctl = p['controller_server']['ros__parameters']['FollowPath']
    ctl.update(min_vel_x=-speed, max_vel_x=speed, min_vel_y=-speed,
               max_vel_y=speed, max_speed_xy=speed)
    sm = p['velocity_smoother']['ros__parameters']
    sm['max_velocity'][:2] = [speed]*2
    sm['min_velocity'][:2] = [-speed]*2
    for name in ('global_costmap', 'local_costmap'):
        cfg = p[name][name]['ros__parameters']
        cfg['plugins'].insert(cfg['plugins'].index('inflation_layer'), LAYER)
        cfg[LAYER] = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True,
            footprint_clearing_enabled=False, combination_method=2,
            observation_sources='spill', spill=dict(topic=CLOUD,
            data_type='PointCloud2', marking=True, clearing=False,
            min_obstacle_height=0.0, max_obstacle_height=2.0,
            obstacle_min_range=0.0, obstacle_max_range=30.0))
    return p


def rviz_params(source):
    p = copy.deepcopy(source)
    displays = p['Visualization Manager']['Displays']
    def topic(name):
        return {'Value':name, 'Depth':5, 'History Policy':'Keep Last',
                'Durability Policy':'Transient Local', 'Reliability Policy':'Reliable'}
    for name, suffix, color, z in [
            ('BEFORE - baseline','before','255; 180; 0',0.09),
            ('AFTER - detour','after','0; 255; 80',0.12),
            ('ACTUAL - robot track','actual','0; 190; 255',0.15)]:
        displays.append({'Class':'rviz_default_plugins/Path','Name':name,
            'Enabled':True,'Value':True,'Topic':topic('/spill_demo/'+suffix),
            'Color':color,'Alpha':1,'Line Style':'Billboards','Line Width':0.055,
            'Pose Style':'None','Buffer Length':1,'Offset':{'X':0,'Y':0,'Z':z}})
    displays.append({'Class':'rviz_default_plugins/MarkerArray',
        'Name':'CCTV spill / goal','Enabled':True,'Value':True,
        'Topic':topic('/spill_demo/markers')})
    displays.append({'Class':'rviz_default_plugins/PointCloud2','Name':'Virtual spill cloud',
        'Enabled':True,'Value':True,'Topic':dict(topic(CLOUD), **{'Durability Policy':'Volatile'}),
        'Style':'Points','Size (Pixels)':3,'Color Transformer':'FlatColor',
        'Color':'255; 35; 35','Alpha':1})
    return p
