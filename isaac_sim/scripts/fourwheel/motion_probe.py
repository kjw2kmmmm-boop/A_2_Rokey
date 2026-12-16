#!/usr/bin/env python3
"""Isolated ROS Jazzy plan-motion probe through existing team NAV gate."""
import argparse
import base64
import csv
from collections import deque
import json
import math
import socket
import signal
import time
from pathlib import Path
from tf_audit import inspect as inspect_tf
from clearance import check_grid, straight_plan, scan_points, distance_segment
from v0602b_policy import motion_key
from v0602b_goals import GOALS, Goals, angle
from stop_localization import settled_evidence


def stamp_ns(stamp):
    return int(stamp.sec)*1_000_000_000+int(stamp.nanosec)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def map_pixel(grid, x, y):
    p=grid.info.origin.position; h=yaw(grid.info.origin.orientation)
    dx=x-p.x;dy=y-p.y;c=math.cos(h);s=math.sin(h)
    return (c*dx+s*dy)/grid.info.resolution,(-s*dx+c*dy)/grid.info.resolution


def is_free(grid,x,y):
    u,v=map_pixel(grid,x,y); i,j=math.floor(u),math.floor(v)
    return 0<=i<grid.info.width and 0<=j<grid.info.height and grid.data[j*grid.info.width+i]==0


def scan_evidence(grid, scan, transform, out, map_png):
    """Record scan/map overlay; this is a diagnostic, not coordinate calibration."""
    p=transform.transform.translation;q=transform.transform.rotation
    h=yaw(q); c=math.cos(h); s=math.sin(h)
    points=[]; hits=0; n=math.ceil(.15/grid.info.resolution)
    for i,r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min<=r<scan.range_max:
            continue
        ang=scan.angle_min+i*scan.angle_increment; lx=r*math.cos(ang);ly=r*math.sin(ang)
        # Full quaternion rotation, not a second guessed LiDAR yaw correction.
        ux=q.x;uy=q.y;uz=q.z;uw=q.w
        tx=-2*uz*ly;ty=2*uz*lx;tz=2*(ux*ly-uy*lx)
        x=p.x+lx+uw*tx+uy*tz-uz*ty
        y=p.y+ly+uw*ty+uz*tx-ux*tz
        u,v=map_pixel(grid,x,y);ix,iy=math.floor(u),math.floor(v)
        if not 0<=ix<grid.info.width or not 0<=iy<grid.info.height:continue
        near=any(grid.data[j*grid.info.width+k]>=65 for j in range(max(0,iy-n),min(grid.info.height,iy+n+1)) for k in range(max(0,ix-n),min(grid.info.width,ix+n+1)) if math.hypot(k+.5-u,j+.5-v)*grid.info.resolution<=.15)
        points.append((x,y,u,grid.info.height-v,int(near)));hits+=int(near)
    with (out/'scan_map_points.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['map_x_m','map_y_m','image_x_px','image_y_px','occupied_within_0p15m']);w.writerows(points)
    image=base64.b64encode(map_png.read_bytes()).decode()
    circles=''.join(f'<circle cx="{u:.3f}" cy="{v:.3f}" r="1.4" fill="{"#16a34a" if near else "#dc2626"}"/>' for _,_,u,v,near in points)
    (out/'scan_map_overlay.svg').write_text(f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" viewBox="0 0 {grid.info.width} {grid.info.height}"><image width="{grid.info.width}" height="{grid.info.height}" xlink:href="data:image/png;base64,{image}"/>{circles}</svg>')
    return {'scan_stamp_ns':stamp_ns(scan.header.stamp),'scan_frame':scan.header.frame_id,'finite_in_map_endpoints':len(points),'near_occupied_count':hits,'near_occupied_fraction':hits/len(points) if points else None,'diagnostic_only':True}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--map-png',type=Path,required=True)
    p.add_argument('--config',type=Path,required=True);p.add_argument('--tf-audit',type=Path,required=True);p.add_argument('--token',required=True);p.add_argument('--state-port',type=int,default=46303);p.add_argument('--stop-port',type=int,default=46304)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True);cfg=json.loads(a.config.read_text())
    if cfg['goal_distance_m']!=.5 or abs(cfg['goal_turn_rad']-math.pi/2)>1e-9 or cfg['sweep_radius_m']!=.75:raise ValueError('Unexpected fixed diagnostic route or envelope')
    if GOALS != (('straight', cfg['goal_distance_m']), ('pivot', cfg['goal_turn_rad'])):raise ValueError('Goal sequencer/config mismatch')
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav2_msgs.action import ComputePathToPose
    from nav2_msgs.msg import Costmap
    from std_msgs.msg import String
    from solvent.phase1_b.contract import NAV_RAW, NAV_AUTH, OWNER_REQUEST, OWNER_STATE
    from lifecycle_msgs.srv import ChangeState, GetState
    from std_srvs.srv import Empty
    from lifecycle_msgs.msg import Transition, State
    from action_msgs.msg import GoalStatus
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer,TransformListener,TransformBroadcaster,TransformException
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=rclpy.create_node('v0603c_localization_probe',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.bind(('127.0.0.1',a.state_port));sock.setblocking(False)
    broadcaster=TransformBroadcaster(node);odom_pub=node.create_publisher(Odometry,'/odom',10)
    buffer=Buffer(node=node);listener=TransformListener(buffer,node)
    result={'status':'FAILED','motion_requested':False,'traffic_permission':False,'map_recalibrated':False,'checks':{},'counts':{},'edge_sources':{}}
    stop_requested = False
    costmap_wall=None;owner_state=None;owner_wall=None;requested_owner='IDLE'
    last_request=last_cmd_pub=0.;desired=(0.,0.);motion_active=False;clear_until=0.
    seq=0;authorized_nonzero=0;forwarded=0;forbidden=0;owner_events=[]
    raw_pub=node.create_publisher(Twist,NAV_RAW,10)
    owner_pub=node.create_publisher(String,OWNER_REQUEST,10)
    def owner_matches(owner):
        return owner_state is not None and owner_wall is not None and time.monotonic()-owner_wall<.3 and owner_state.get('session')==a.token and owner_state.get('owner')==owner and owner_state.get('fault') is False
    def gate_identity():
        return all(len(e)==1 and e[0].node_name=='phase1_b_gate' for e in (
            node.get_publishers_info_by_topic(NAV_AUTH),node.get_publishers_info_by_topic(OWNER_STATE))) and sorted(
            e.node_name for e in node.get_subscriptions_info_by_topic(NAV_RAW))==['phase1_b_gate','v0603c_localization_probe'] and node.count_publishers(NAV_RAW)==1 and node.count_publishers(OWNER_REQUEST)==1
    def request_owner(owner):
        owner_pub.publish(String(data=json.dumps({'session':a.token,'owner':owner})))
    def raw(v=0.,w=0.):
        m=Twist();m.linear.x=v;m.angular.z=w;raw_pub.publish(m)
    def owner_cb(m):
        nonlocal owner_state,owner_wall
        d=json.loads(m.data)
        if d!=owner_state:owner_events.append(d)
        owner_state=d;owner_wall=time.monotonic()
    def authorized_cb(m):
        nonlocal seq,authorized_nonzero,forwarded,forbidden
        vals=[m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z]
        if not all(map(math.isfinite,vals)) or any(abs(v)>1e-6 for v in vals[1:5]):
            raise RuntimeError('Unsupported authorized Twist axes')
        key=motion_key(vals[0],vals[5])
        if key:
            authorized_nonzero+=1
            if not motion_active or requested_owner!='NAV' or not owner_matches('NAV') or time.monotonic()>clear_until:
                forbidden+=1
                # Stale nonzero message is never forwarded, even during stopping.
                vals[0]=vals[5]=0.
                if motion_active:raise RuntimeError('Nonzero authorization without live guard')
        seq+=1
        sock.sendto(json.dumps({'token':a.token,'seq':seq,'vx':vals[0],'wz':vals[5]}).encode(),('127.0.0.1',a.stop_port))
        forwarded+=1
    def costmap_cb(m):
        nonlocal costmap_wall
        latest['costmap']=m;costmap_wall=time.monotonic();count('costmap')

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    counts=result['counts'];checks=result['checks'];edges={};latest={};scan_queue=deque(maxlen=40);clock_ns=-1;last_packet_ns=-1;clock_reset=False;last_packet_wall=None;last_scan_wall=None;last_clock_wall=None;bad_odom=0;nonzero_commands=0
    def count(k):counts[k]=counts.get(k,0)+1
    def clock_cb(m):
        nonlocal clock_ns,clock_reset,last_clock_wall
        ns=stamp_ns(m.clock)
        if ns<clock_ns:clock_reset=True
        clock_ns=ns;last_clock_wall=time.monotonic();count('clock')
    def scan_cb(m):
        nonlocal last_scan_wall
        count('corrected_scan');latest['scan']=m;scan_queue.append(m);last_scan_wall=time.monotonic()
    def raw_cb(m):count('raw_scan');latest['raw']=m
    def grid_cb(m):count('map');latest['map']=m
    def amcl_cb(m):count('amcl_pose');latest['amcl']=m
    def tf_cb(m,info):
        # Jazzy rclpy may not expose writer GID; this is observational only.
        gid='python_callback_observed'
        if 'python_message_info_keys' not in result:
            result['python_message_info_keys']=sorted(info.keys()) if isinstance(info,dict) else [type(info).__name__]
        for tr in m.transforms:
            edge=tr.header.frame_id+'->'+tr.child_frame_id
            edges.setdefault(edge,set()).add(gid);count('tf_transforms')
    def cmd_cb(m):
        nonlocal nonzero_commands
        if any(abs(v)>1e-8 for v in (m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z)):nonzero_commands+=1
    qos_map=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    qos_tf=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT)
    # Subscriptions retained by Node; TF listener also subscribes for timestamped lookups.
    node.create_subscription(Clock,'/clock',clock_cb,qos_profile_sensor_data)
    node.create_subscription(LaserScan,'/scan',raw_cb,qos_profile_sensor_data)
    node.create_subscription(LaserScan,'/scan_corrected',scan_cb,qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,'/map',grid_cb,qos_map)
    node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',amcl_cb,qos_profile_sensor_data)
    node.create_subscription(TFMessage,'/tf',tf_cb,qos_tf)
    node.create_subscription(Twist,NAV_RAW,cmd_cb,10)
    node.create_subscription(Twist,NAV_AUTH,authorized_cb,10)
    node.create_subscription(String,OWNER_STATE,owner_cb,10)
    node.create_subscription(Costmap,'/global_costmap/costmap_raw',costmap_cb,qos_profile_sensor_data)
    client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
    change=node.create_client(ChangeState,'/planner_server/change_state');state_cli=node.create_client(GetState,'/planner_server/get_state')
    nomotion=node.create_client(Empty,'/request_nomotion_update')
    def send_control(control):
        for _ in range(3):sock.sendto(json.dumps({'token':a.token,'control':control}).encode(),('127.0.0.1',a.stop_port))
    def spin():
        nonlocal last_packet_ns,last_packet_wall,bad_odom,last_request,last_cmd_pub
        if stop_requested or not rclpy.ok():
            raise RuntimeError('ROS probe stopped by runner or context shutdown')
        rclpy.spin_once(node,timeout_sec=.01)
        while True:
            try:buf,_=sock.recvfrom(8192)
            except BlockingIOError:break
            d=json.loads(buf)
            if d.get('token')!=a.token:continue
            ns=round(d['stamp']*1e9)
            if ns<=last_packet_ns:continue
            vals=[d[k] for k in ('x','y','yaw','vx','wz')]
            if not all(map(math.isfinite,vals)):bad_odom+=1;raise RuntimeError('Nonfinite fused odometry')
            last_packet_ns=ns;last_packet_wall=time.monotonic();latest['state']=d;count('odom')
            with (a.out/'motion_states.jsonl').open('a') as f:f.write(json.dumps(d,allow_nan=False)+'\n')
            od=Odometry();od.header.stamp.sec=ns//10**9;od.header.stamp.nanosec=ns%10**9
            od.header.frame_id='odom';od.child_frame_id='base_link';od.pose.pose.position.x=d['x'];od.pose.pose.position.y=d['y']
            od.pose.pose.orientation.z=math.sin(d['yaw']/2);od.pose.pose.orientation.w=math.cos(d['yaw']/2)
            od.twist.twist.linear.x=d['vx'];od.twist.twist.angular.z=d['wz']
            for i,v in enumerate([.01,.04,1e6,1e6,1e6,.01]):od.pose.covariance[i*7]=v
            for i,v in enumerate([.01,1e6,1e6,1e6,1e6,.01]):od.twist.covariance[i*7]=v
            odom_pub.publish(od);tr=TransformStamped();tr.header=od.header;tr.child_frame_id='base_link';tr.transform.translation.x=d['x'];tr.transform.translation.y=d['y'];tr.transform.rotation=od.pose.pose.orientation;broadcaster.sendTransform(tr)
        if clock_reset:raise RuntimeError('Clock reset')
        now=time.monotonic()
        if last_packet_wall and now-last_packet_wall>15:raise RuntimeError('Odometry stream lost')
        if owner_state and owner_state.get('fault'):raise RuntimeError('Team gate fault')
        if now-last_request>=.1:
            request_owner(requested_owner);last_request=now
        if now-last_cmd_pub>=.05:
            v,w=desired
            if (v or w) and (not motion_active or not owner_matches('NAV') or now>clear_until or last_packet_wall is None or now-last_packet_wall>cfg['odom_age_wall_sec'] or last_scan_wall is None or now-last_scan_wall>cfg['scan_age_wall_sec']):
                raw();raise RuntimeError('Command guard or NAV lease expired')
            raw(v,w);last_cmd_pub=now
    def wait_future(future,seconds):
        end=time.monotonic()+seconds
        while not future.done() and time.monotonic()<end:spin()
        if not future.done():raise RuntimeError('ROS future timeout')
        return future.result()
    def transition(t):
        req=ChangeState.Request();req.transition.id=t
        if not wait_future(change.call_async(req),45).success:raise RuntimeError('Planner lifecycle transition failed')
    def frames_ready():
        if not all(k in latest for k in ('state','map','scan','amcl','raw')):return None
        if counts.get('odom',0)<20 or counts.get('corrected_scan',0)<5 or counts.get('clock',0)<20:return None
        if time.monotonic()-min(last_packet_wall,last_scan_wall,last_clock_wall)>10:return None
        # Retain recent scans so a scan arriving before its matching odometry TF
        # can be evaluated when that TF becomes available.
        for scan in reversed(scan_queue):
            ns=stamp_ns(scan.header.stamp)
            if scan.header.frame_id!='lidar_2d' or ns<=0 or len(scan.ranges)<2:continue
            if abs(scan.angle_max-(scan.angle_min+(len(scan.ranges)-1)*scan.angle_increment))>1e-4:continue
            if not all(math.isfinite(x) for x in (scan.angle_min,scan.angle_max,scan.angle_increment,scan.range_min,scan.range_max)):continue
            if max(abs(clock_ns-last_packet_ns),abs(clock_ns-ns))>1_500_000_000:continue
            try:
                sensor=buffer.lookup_transform('map','lidar_2d',Time.from_msg(scan.header.stamp))
                body=buffer.lookup_transform('map','base_link',Time.from_msg(scan.header.stamp))
                buffer.lookup_transform('base_link','lidar_2d',Time.from_msg(scan.header.stamp))
                return sensor,body,scan
            except TransformException:continue
        return None
    def clearance_now(goal_xy, start_xy):
        """Return a current timestamped pose and verify the remaining conservative swept area."""
        now=time.monotonic()
        if not all(k in latest for k in ('costmap','map','scan','state')):raise RuntimeError('Clearance inputs unavailable')
        if last_clock_wall is None or now-last_clock_wall>cfg['odom_age_wall_sec']:raise RuntimeError('Native clock stale')
        cm=latest['costmap'];grid=latest['map']
        if cm.header.frame_id!='map' or grid.header.frame_id!='map':raise RuntimeError('Costmap frame mismatch')
        for wall,cap,label in ((last_packet_wall,cfg['odom_age_wall_sec'],'odom'),(last_scan_wall,cfg['scan_age_wall_sec'],'scan'),(costmap_wall,cfg['costmap_age_wall_sec'],'costmap')):
            if wall is None or now-wall>cap:raise RuntimeError('Stale '+label)
        if not -100_000_000<=clock_ns-last_packet_ns<=cfg['odom_age_sim_sec']*1e9:raise RuntimeError('Odom stamp stale or future')
        age=clock_ns-stamp_ns(cm.header.stamp)
        if not -100_000_000<=age<=cfg['costmap_age_sim_sec']*1e9:raise RuntimeError('Costmap stamp stale or future')
        selected=None
        for sc in reversed(scan_queue):
            age=clock_ns-stamp_ns(sc.header.stamp)
            if not -100_000_000<=age<=cfg['scan_age_sim_sec']*1e9:continue
            if sc.header.frame_id!='lidar_2d' or len(sc.ranges)<2 or abs(sc.angle_max-(sc.angle_min+(len(sc.ranges)-1)*sc.angle_increment))>1e-4:continue
            try:
                tf=buffer.lookup_transform('map','lidar_2d',Time.from_msg(sc.header.stamp))
                body=buffer.lookup_transform('map','base_link',Time.from_msg(sc.header.stamp))
                selected=(sc,tf,body);break
            except TransformException:continue
        if selected is None:raise RuntimeError('Fresh timestamped scan transform unavailable')
        sc,tf,body=selected
        current=(body.transform.translation.x,body.transform.translation.y)
        if distance_segment(*current,start_xy,goal_xy)>cfg['position_guard_m']:raise RuntimeError('Robot left diagnostic path envelope')
        # Cover the entire accepted straight corridor, including both stopping and
        # rotation disks, even during a small goal correction.
        radius=cfg['sweep_radius_m']
        for name,data,width,height,res,origin,blocked in (
            ('map',grid.data,grid.info.width,grid.info.height,grid.info.resolution,grid.info.origin,lambda v:v<0 or v>=65),
            ('costmap',cm.data,cm.metadata.size_x,cm.metadata.size_y,cm.metadata.resolution,cm.metadata.origin,lambda v:v>=254)):
            ok,reason=check_grid(data,width,height,res,(origin.position.x,origin.position.y,yaw(origin.orientation)),start_xy,goal_xy,radius,blocked)
            if not ok:raise RuntimeError(name+' swept clearance: '+reason)
            ok,reason=check_grid(data,width,height,res,(origin.position.x,origin.position.y,yaw(origin.orientation)),current,current,radius,blocked)
            if not ok:raise RuntimeError(name+' actual pose disk: '+reason)
        points=scan_points(sc,tf)
        if len(points)<10:raise RuntimeError('Insufficient finite LiDAR endpoints')
        nearest=min(distance_segment(*p,start_xy,goal_xy) for p in points)
        if nearest<=radius or min(math.dist(p,current) for p in points)<=radius:raise RuntimeError('Live LiDAR intersects swept capsule or actual pose disk: '+str(nearest))
        if not gate_identity():raise RuntimeError('Unexpected Gate endpoint')
        audit=inspect_tf(a.tf_audit,node)
        if not audit['pass']:raise RuntimeError('TF writer changed: '+str(audit['errors']))
        if not all(node.count_publishers(t)==1 for t in ('/clock','/odom','/scan','/scan_corrected','/map','/global_costmap/costmap_raw')):
            raise RuntimeError('Sensor/costmap publisher changed')
        return body, {'stamp_ns':stamp_ns(sc.header.stamp),'min_scan_clearance_m':nearest,'radius_m':radius,
            'position_xy_m':list(current),'map_yaw_rad':yaw(body.transform.rotation),
            'scan_age_sim_sec':(clock_ns-stamp_ns(sc.header.stamp))/1e9,
            'costmap_age_sim_sec':(clock_ns-stamp_ns(cm.header.stamp))/1e9}
    error=None;goal_handle=None
    try:
        end=time.monotonic()+270; ready=None
        while time.monotonic()<end:
            spin();ready=frames_ready()
            if ready:break
        if not ready:raise RuntimeError('Missing native scan/map/AMCL/timestamped TF chain')
        sensor,body,scan=ready;grid=latest['map']
        result['scan_alignment']=scan_evidence(grid,scan,sensor,a.out,a.map_png)
        result['localized_pose']={'frame':'map','stamp_ns':stamp_ns(body.header.stamp),'x_m':body.transform.translation.x,'y_m':body.transform.translation.y,'yaw_rad':yaw(body.transform.rotation)}
        result['ground_truth_snapshot']=latest['state'].get('truth_world_xyz')
        result['amcl_covariance']=[float(v) if math.isfinite(v) else None for v in latest['amcl'].pose.covariance]
        checks['scan_map_tf_at_observation']=True
        checks['scan_geometry_valid']=True
        checks['scan_finite_endpoints']=result['scan_alignment']['finite_in_map_endpoints']>=10
        checks['map_metadata_reused']=grid.header.frame_id=='map' and abs(grid.info.resolution-.05)<1e-6 and abs(grid.info.origin.position.x+.5)<1e-6 and abs(grid.info.origin.position.y+.5)<1e-6 and abs(yaw(grid.info.origin.orientation))<1e-6
        checks['initial_pose_plausible']=math.hypot(body.transform.translation.x-1.,body.transform.translation.y-6.)<.5 and abs(yaw(body.transform.rotation))<.5
        checks['single_clock_odom_scan_publishers']=all(node.count_publishers(t)==1 for t in ('/clock','/odom','/scan','/scan_corrected','/map'))
        end=time.monotonic()+15
        while True:
            result['tf_writer_audit']=inspect_tf(a.tf_audit,node)
            if result['tf_writer_audit']['pass'] or time.monotonic()>=end:break
            spin()
        checks['tf_edge_unique']=result['tf_writer_audit']['pass']
        checks['clock_and_odom_live']=abs(clock_ns-last_packet_ns)<1_500_000_000 and not clock_reset
        if not all(checks.values()):raise RuntimeError('Localization checks failed: '+str(checks))
        # Existing planner only. No controller_server, BT navigator, behavior server, or cmd publisher.
        end=time.monotonic()+30
        while time.monotonic()<end and not (change.service_is_ready() and state_cli.service_is_ready()):spin()
        if not (change.service_is_ready() and state_cli.service_is_ready()):raise RuntimeError('Planner lifecycle unavailable')
        current=wait_future(state_cli.call_async(GetState.Request()),10).current_state.id
        if current==State.PRIMARY_STATE_UNCONFIGURED:transition(Transition.TRANSITION_CONFIGURE);current=State.PRIMARY_STATE_INACTIVE
        if current==State.PRIMARY_STATE_INACTIVE:transition(Transition.TRANSITION_ACTIVATE)
        checks['planner_active']=wait_future(state_cli.call_async(GetState.Request()),10).current_state.id==State.PRIMARY_STATE_ACTIVE
        end=time.monotonic()+20
        while not client.server_is_ready() and time.monotonic()<end:spin()
        if not client.server_is_ready():raise RuntimeError('ComputePathToPose unavailable')
        x=body.transform.translation.x;y=body.transform.translation.y;h=yaw(body.transform.rotation)
        attempts=[];path=None
        for direction in (h,):
            gx=x+cfg['goal_distance_m']*math.cos(direction);gy=y+cfg['goal_distance_m']*math.sin(direction)
            goal_yaw=direction+cfg['goal_turn_rad']
            if not is_free(grid,gx,gy):continue
            goal=ComputePathToPose.Goal();goal.goal.header.frame_id='map';goal.goal.header.stamp=node.get_clock().now().to_msg();goal.goal.pose.position.x=gx;goal.goal.pose.position.y=gy;goal.goal.pose.orientation.z=math.sin(goal_yaw/2);goal.goal.pose.orientation.w=math.cos(goal_yaw/2);goal.planner_id='GridBased';goal.use_start=False
            goal_handle=wait_future(client.send_goal_async(goal),10)
            if not goal_handle.accepted:attempts.append({'goal':[gx,gy],'accepted':False});continue
            response=wait_future(goal_handle.get_result_async(),25)
            path=response.result.path
            attempt={'goal':[gx,gy],'action_status':response.status,'poses':len(path.poses),'error_code':int(getattr(response.result,'error_code',0))}
            attempts.append(attempt)
            if response.status==GoalStatus.STATUS_SUCCEEDED and len(path.poses)>=2 and path.header.frame_id=='map' and math.hypot(path.poses[-1].pose.position.x-gx,path.poses[-1].pose.position.y-gy)<=.15:break
            path=None
        result['planning_attempts']=attempts
        checks['existing_nav2_plan']=path is not None
        if path is not None:
            with (a.out/'planned_path.csv').open('w',newline='') as f:
                writer=csv.writer(f);writer.writerow(['map_x_m','map_y_m','yaw_rad']);writer.writerows((p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation)) for p in path.poses)
        if path is None:raise RuntimeError('No valid forward diagnostic plan')
        start_xy=(x,y);goal_xy=(gx,gy)
        pts=[(p.pose.position.x,p.pose.position.y) for p in path.poses]
        checks['straight_plan_valid']=straight_plan(pts,start_xy,goal_xy,cfg['path_cross_track_max_m']) and all(p.header.frame_id=='map' for p in path.poses)
        checks['no_motion_before_validation']=nonzero_commands==0 and authorized_nonzero==0
        if not all(checks.values()):raise RuntimeError('Pre-motion checks failed: '+str(checks))
        result['route']={'start_xy_m':list(start_xy),'goal_xy_m':list(goal_xy),'goal_yaw_rad':goal_yaw,
                         'sweep_radius_m':cfg['sweep_radius_m'],'scope':'isolated fixed straight plan then final pivot'}
        # Initial clearance must become valid within a bounded time. No nonzero
        # commands or NAV request are made while data are incomplete.
        deadline=time.monotonic()+60
        last_reason=None
        while time.monotonic()<deadline:
            spin()
            try:
                if not owner_matches('IDLE'):raise RuntimeError('Waiting for team IDLE acknowledgement')
                if not latest.get('state',{}).get('stop_ready'):raise RuntimeError('Waiting for continuous physical stop')
                body,evidence=clearance_now(goal_xy,start_xy)
                if abs(angle(yaw(body.transform.rotation)-h))>cfg['path_start_heading_max_rad']:raise RuntimeError('Initial heading differs from straight plan')
                if math.dist(tuple(evidence['position_xy_m']),start_xy)>.025:raise RuntimeError('Initial pose changed after planning')
                result['initial_clearance']=evidence
                break
            except RuntimeError as exc:
                last_reason=str(exc)
        else:
            result['pre_motion_hold_reason']=last_reason
            raise RuntimeError('Initial clearance/IDLE preflight failed: '+str(last_reason))
        checks['initial_clearance']=True
        requested_owner='NAV';request_owner('NAV')
        deadline=time.monotonic()+5
        while time.monotonic()<deadline and not owner_matches('NAV'):spin()
        if not owner_matches('NAV'):raise RuntimeError('NAV lease unavailable')
        if not nomotion.service_is_ready():raise RuntimeError('AMCL nomotion update service unavailable')
        goals=Goals();motion_active=True;result['motion_requested']=True
        pending=None;result['amcl_stop_updates']=[]
        last_check=0.;last_goal_stamp=None;deadline=time.monotonic()+cfg['motion_timeout_wall_sec']
        with (a.out/'clearance_trace.jsonl').open('w',buffering=1) as evidence_log:
            while time.monotonic()<deadline:
                # Do not carry a nonzero command through a missed clearance deadline.
                spin()
                now=time.monotonic()
                if now-last_check>=cfg['sweep_recheck_wall_sec']:
                    body,evidence=clearance_now(goal_xy,start_xy)
                    evidence_log.write(json.dumps(evidence,allow_nan=False)+'\n')
                    last_check=now;clear_until=time.monotonic()+.5
                if not owner_matches('NAV'):raise RuntimeError('NAV lease lost')
                state=latest['state']
                # A recent scan-time TF can still contain an OLD AMCL correction.
                # Require a genuinely new /amcl_pose after each physical stop.
                qualified=None
                if goals.phase=='STOP':
                    desired=(0.,0.)
                    key=(goals.i,goals.attempt,goals.stop_t)
                    if pending is not None and pending['key']!=key:pending=None
                    stopped=state.get('stop_ready') and float(state['t'])-goals.stop_t>=1.1
                    if not stopped:
                        pending=None
                    elif pending is None:
                        raw()
                        prev=latest.get('amcl')
                        cutoff=max(round(float(state['t'])*1e9),clock_ns,stamp_ns(prev.header.stamp) if prev is not None else 0)
                        pending={'key':key,'cutoff':cutoff,'wall':now,'future':nomotion.call_async(Empty.Request())}
                    else:
                        if now-pending['wall']>30:raise RuntimeError('Fresh stopped AMCL update/TF agreement timeout')
                        fut=pending['future']
                        if fut.done():
                            if fut.result() is None:raise RuntimeError('AMCL nomotion service failed')
                            am=latest.get('amcl')
                            if am is not None:
                                ap=am.pose.pose;cov=am.pose.covariance
                                qualified=settled_evidence(evidence, pending['cutoff'], clock_ns,
                                    stamp_ns(am.header.stamp), am.header.frame_id,
                                    (ap.position.x,ap.position.y,yaw(ap.orientation)),(cov[0],cov[7],cov[35]))
                    if qualified is None or qualified['stamp_ns']/1e9>float(state['t'])+.1:
                        continue
                    result['amcl_stop_updates'].append({'goal_index':goals.i+1,'attempt':goals.attempt,
                        'request_after_ns':pending['cutoff'],**qualified})
                else:
                    pending=None
                desired=goals.tick(state, qualified if goals.phase=='STOP' else evidence, result['route'])
                result['goal_records']=goals.records
                if goals.done and state.get('stop_ready'):
                    desired=(0.,0.);raw()
                    body,evidence=clearance_now(goal_xy,start_xy)
                    result['final_clearance']=evidence
                    result['final_map_pose']={'x_m':body.transform.translation.x,'y_m':body.transform.translation.y,'yaw_rad':yaw(body.transform.rotation),'stamp_ns':stamp_ns(body.header.stamp)}
                    break
            else:raise RuntimeError('Motion sequence timeout')
        # Final comparison is from AMCL/TF; independent truth checks are offline.
        f=result['final_map_pose']
        result['final_map_position_error_m']=math.dist((f['x_m'],f['y_m']),goal_xy)
        result['final_map_yaw_error_rad']=abs(angle(f['yaw_rad']-goal_yaw))
        checks['goals_complete']=goals.done and len(goals.records)==2 and all(g['goal_pass'] and g['map_settled_pass'] for g in goals.records)
        checks['fresh_amcl_at_each_stop']=len(result['amcl_stop_updates'])>=sum(1+g['corrections'] for g in goals.records) and all(x['amcl_stamp_ns']>x['request_after_ns'] for x in result['amcl_stop_updates'])
        checks['final_map_goal']=result['final_map_position_error_m']<=cfg['map_goal_position_tolerance_m'] and result['final_map_yaw_error_rad']<=cfg['map_goal_yaw_tolerance_rad']
        checks['final_stop_confirmed']=latest['state'].get('stop_ready') is True
        # Keep NAV until the zero command and stop-ready condition were observed.
        desired=(0.,0.);raw();requested_owner='IDLE';request_owner('IDLE')
        deadline=time.monotonic()+5
        while time.monotonic()<deadline and not owner_matches('IDLE'):spin()
        checks['final_idle_ack']=owner_matches('IDLE')
        motion_active=False
        result['tf_writer_audit_final']=inspect_tf(a.tf_audit,node)
        checks['tf_edge_unique']=result['tf_writer_audit_final']['pass']
        checks['single_clock_odom_scan_publishers']=all(node.count_publishers(t)==1 for t in ('/clock','/odom','/scan','/scan_corrected','/map'))
        checks['gate_authorization']=gate_identity() and authorized_nonzero>0 and forbidden==0
        if not all(checks.values()):raise RuntimeError('Motion checks failed: '+str(checks))
        result['status']='PLAN_MOTION_DIAGNOSTIC_COMPLETE'
        send_control('finish')
    except BaseException as exc:
        error=repr(exc);print(error,flush=True)
        desired=(0.,0.);motion_active=False;requested_owner='IDLE'
        try:raw();request_owner('IDLE')
        except Exception as stop_exc:result['gate_stop_error']=repr(stop_exc)
        if goal_handle is not None and goal_handle.accepted:
            try:goal_handle.cancel_goal_async()
            except Exception as cancel_exc:result['cancel_error']=repr(cancel_exc)
        try:send_control('abort')
        except Exception as stop_exc:result['abort_error']=repr(stop_exc)
    finally:
        result['gate']={'authorized_nonzero':authorized_nonzero,'forwarded':forwarded,'forbidden':forbidden,'owner_events':owner_events}
        result['error']=error;result['edge_sources']={k:sorted(v) for k,v in edges.items()};result['bad_odom']=bad_odom;result['nonzero_commands']=nonzero_commands
        result['publishers'] = {}
        for t in ('/clock','/odom','/scan','/scan_corrected','/map','/tf','/cmd_vel','/phase1_b/authorized_cmd_vel'):
            try:
                if not rclpy.ok():
                    raise RuntimeError('ROS context unavailable')
                result['publishers'][t] = [{'name':x.node_name,'namespace':x.node_namespace,'gid':bytes(x.endpoint_gid).hex(),'qos':str(x.qos_profile)} for x in node.get_publishers_info_by_topic(t)]
            except Exception as exc:
                result.setdefault('publisher_query_errors', {})[t] = repr(exc)
        if result.get('publisher_query_errors'):
            result['status'] = 'FAILED'
            error = error or 'Publisher evidence unavailable'
            result['error'] = error
        temp = a.out/'summary.tmp'
        temp.write_text(json.dumps(result,indent=2,allow_nan=False))
        temp.replace(a.out/'summary.json')
        print(json.dumps(result,indent=2,allow_nan=False),flush=True)
        sock.close();node.destroy_node();rclpy.try_shutdown()
    return 0 if error is None and result['status']=='PLAN_MOTION_DIAGNOSTIC_COMPLETE' else 1

if __name__=='__main__':raise SystemExit(main())
