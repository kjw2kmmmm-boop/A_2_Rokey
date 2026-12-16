#!/usr/bin/env python3
"""Non-actuating ROS Jazzy probe: native scans/clock, fused odom, AMCL and planner."""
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
    p.add_argument('--tf-audit',type=Path,required=True);p.add_argument('--token',required=True);p.add_argument('--state-port',type=int,default=46303);p.add_argument('--stop-port',type=int,default=46304)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav2_msgs.action import ComputePathToPose
    from lifecycle_msgs.srv import ChangeState, GetState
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
    node.create_subscription(Twist,'/cmd_vel',cmd_cb,10)
    client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
    change=node.create_client(ChangeState,'/planner_server/change_state');state_cli=node.create_client(GetState,'/planner_server/get_state')
    def send_control(control):
        for _ in range(3):sock.sendto(json.dumps({'token':a.token,'control':control}).encode(),('127.0.0.1',a.stop_port))
    def spin():
        nonlocal last_packet_ns,last_packet_wall,bad_odom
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
            od=Odometry();od.header.stamp.sec=ns//10**9;od.header.stamp.nanosec=ns%10**9
            od.header.frame_id='odom';od.child_frame_id='base_link';od.pose.pose.position.x=d['x'];od.pose.pose.position.y=d['y']
            od.pose.pose.orientation.z=math.sin(d['yaw']/2);od.pose.pose.orientation.w=math.cos(d['yaw']/2)
            od.twist.twist.linear.x=d['vx'];od.twist.twist.angular.z=d['wz']
            for i,v in enumerate([.01,.04,1e6,1e6,1e6,.01]):od.pose.covariance[i*7]=v
            for i,v in enumerate([.01,1e6,1e6,1e6,1e6,.01]):od.twist.covariance[i*7]=v
            odom_pub.publish(od);tr=TransformStamped();tr.header=od.header;tr.child_frame_id='base_link';tr.transform.translation.x=d['x'];tr.transform.translation.y=d['y'];tr.transform.rotation=od.pose.pose.orientation;broadcaster.sendTransform(tr)
        if clock_reset or nonzero_commands:raise RuntimeError('Clock reset or unexpected motion command')
        if last_packet_wall and time.monotonic()-last_packet_wall>15:raise RuntimeError('Stationary odometry stream lost')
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
        for angle in (h,h-math.pi/2,h+math.pi/2,h+math.pi):
            gx=x+.75*math.cos(angle);gy=y+.75*math.sin(angle)
            if not is_free(grid,gx,gy):continue
            goal=ComputePathToPose.Goal();goal.goal.header.frame_id='map';goal.goal.header.stamp=node.get_clock().now().to_msg();goal.goal.pose.position.x=gx;goal.goal.pose.position.y=gy;goal.goal.pose.orientation.z=math.sin(angle/2);goal.goal.pose.orientation.w=math.cos(angle/2);goal.planner_id='GridBased';goal.use_start=False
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
        result['tf_writer_audit_final']=inspect_tf(a.tf_audit,node)
        checks['tf_edge_unique']=result['tf_writer_audit_final']['pass']
        checks['single_clock_odom_scan_publishers']=all(node.count_publishers(t)==1 for t in ('/clock','/odom','/scan','/scan_corrected','/map'))
        checks['no_motion_commands']=nonzero_commands==0 and node.count_publishers('/cmd_vel')==0 and node.count_publishers('/phase1_b/authorized_cmd_vel')==0
        if not all(checks.values()):raise RuntimeError('Planning/guard checks failed: '+str(checks))
        result['status']='LOCALIZATION_AND_PLAN_DIAGNOSTIC_COMPLETE'
        send_control('finish')
    except BaseException as exc:
        error=repr(exc);print(error,flush=True)
        if goal_handle is not None and goal_handle.accepted:
            try:goal_handle.cancel_goal_async()
            except Exception as cancel_exc:result['cancel_error']=repr(cancel_exc)
        try:send_control('abort')
        except Exception as stop_exc:result['abort_error']=repr(stop_exc)
    finally:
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
    return 0 if error is None and result['status']=='LOCALIZATION_AND_PLAN_DIAGNOSTIC_COMPLETE' else 1

if __name__=='__main__':raise SystemExit(main())
