#!/usr/bin/env python3
"""Non-actuating ROS Jazzy probe: native scans/clock, fused odom and SLAM Toolbox."""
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


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--tf-audit',type=Path,required=True);p.add_argument('--token',required=True);p.add_argument('--state-port',type=int,default=46303);p.add_argument('--stop-port',type=int,default=46304)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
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
    node.create_subscription(TFMessage,'/tf',tf_cb,qos_tf)
    node.create_subscription(Twist,'/cmd_vel',cmd_cb,10)
    node.create_subscription(Twist,'/phase1_b/authorized_cmd_vel',cmd_cb,10)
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
    def frames_ready():
        if not all(k in latest for k in ('state','map','scan','raw')):return None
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
    error=None
    try:
        end=time.monotonic()+270; ready=None
        while time.monotonic()<end:
            spin();ready=frames_ready()
            if ready:break
        if not ready:raise RuntimeError('Missing native scan/map/SLAM timestamped TF chain')
        sensor,body,scan=ready;grid=latest['map']
        result['localized_pose']={'frame':'map','stamp_ns':stamp_ns(body.header.stamp),'x_m':body.transform.translation.x,'y_m':body.transform.translation.y,'yaw_rad':yaw(body.transform.rotation)}
        result['map_metadata']={'stamp_ns':stamp_ns(grid.header.stamp),'width':grid.info.width,'height':grid.info.height,'resolution_m':grid.info.resolution,'known_cells':sum(v>=0 for v in grid.data),'occupied_cells':sum(v>=65 for v in grid.data)}
        checks['map_has_observations']=grid.header.frame_id=='map' and grid.info.width>0 and grid.info.height>0 and len(grid.data)==grid.info.width*grid.info.height and result['map_metadata']['occupied_cells']>0 and result['map_metadata']['known_cells']>0 and abs(grid.info.resolution-.05)<1e-6
        checks['timestamped_scan_tf']=True
        checks['finite_scan_endpoints']=sum(math.isfinite(r) and scan.range_min<=r<scan.range_max for r in scan.ranges)>=10
        checks['single_clock_odom_scan_publishers']=all(node.count_publishers(t)==1 for t in ('/clock','/odom','/scan','/scan_corrected','/map'))
        checks['slam_only_map_writer']=[x.node_name for x in node.get_publishers_info_by_topic('/map')]==['slam_toolbox']
        end=time.monotonic()+15
        while True:
            result['tf_writer_audit']=inspect_tf(a.tf_audit,node,'slam_toolbox')
            if result['tf_writer_audit']['pass'] or time.monotonic()>=end:break
            spin()
        checks['tf_edge_unique']=result['tf_writer_audit']['pass']
        checks['clock_and_odom_live']=abs(clock_ns-last_packet_ns)<1_500_000_000 and not clock_reset
        checks['no_motion_commands']=nonzero_commands==0 and node.count_publishers('/cmd_vel')==0 and node.count_publishers('/phase1_b/authorized_cmd_vel')==0
        if not all(checks.values()):raise RuntimeError('SLAM stationary checks failed: '+str(checks))
        # Diagnostic map only; never overwrite the team's navigation map.
        with (a.out/'slam_stationary_map.pgm').open('wb') as f:
            f.write(f'P5\n{grid.info.width} {grid.info.height}\n255\n'.encode())
            for j in reversed(range(grid.info.height)):
                f.write(bytes(205 if v<0 else round(254*(1-v/100)) for v in grid.data[j*grid.info.width:(j+1)*grid.info.width]))
        result['tf_writer_audit_final']=inspect_tf(a.tf_audit,node,'slam_toolbox')
        checks['tf_edge_unique_final']=result['tf_writer_audit_final']['pass']
        if not checks['tf_edge_unique_final']:raise RuntimeError('SLAM TF writer changed')
        result['status']='SLAM_STATIONARY_DIAGNOSTIC_COMPLETE'
        send_control('finish')
    except BaseException as exc:
        error=repr(exc);print(error,flush=True)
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
    return 0 if error is None and result['status']=='SLAM_STATIONARY_DIAGNOSTIC_COMPLETE' else 1

if __name__=='__main__':raise SystemExit(main())
