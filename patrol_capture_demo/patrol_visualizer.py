#!/usr/bin/env python3
"""Read-only RViz capture: map TF trail and real patrol progress snapshots.

Subscribes /patrol_capture/status (std_msgs/String, latched).
Publishes /patrol_capture/waypoints (MarkerArray), /patrol_capture/actual_path
(Path), /patrol_capture/target (PoseStamped). No motion or safety commands.
"""
import argparse
import json
import math
from pathlib import Path
import yaml

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from configure import STATUS, WAYPOINTS, ACTUAL, TARGET
from capture_model import TERMINAL, parse_snapshot, should_sample, points_from_config

FRAME='map'
COLORS={
    'pending':(.60,.65,.72,1.),
    'active':(.10,.35,1.,1.),
    'retry':(1.,.60,.05,1.),
    'reached':(.08,.72,.20,1.),
    'skipped':(.94,.13,.12,1.),
    'aborted':(.94,.13,.12,1.),
}


def latch():
    return QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PatrolVisualizer(Node):
    """Collect estimated pose trail; status changes never control the robot."""

    def __init__(self,args,settings):
        super().__init__('patrol_capture_visualizer',parameter_overrides=[
            Parameter('use_sim_time',value=True)])
        self.mode=args.mode
        self.min_translation=float(settings['min_translation_m'])
        self.sample_hz=float(settings['sample_hz'])
        self.stale_ns=int(float(settings['stale_tf_sec'])*1e9)
        self.max_points=int(settings['max_points'])
        if (not math.isfinite(self.min_translation) or self.min_translation<=0
            or not 1<=self.sample_hz<=50 or self.stale_ns<=0 or self.max_points<10):
            raise ValueError('Invalid capture sampling configuration')
        self.points=(points_from_config(yaml.safe_load(args.points.read_text())['points'])
                     if self.mode=='navigation' else [])
        self.phase='waiting'
        self.mission_id=None
        self.recording=self.mode=='slam'  # manual mapping is supported
        self.active_index=None
        self.path=RosPath()
        self.path.header.frame_id=FRAME
        self.previous=None
        self.limit_warned=False
        self.tf=Buffer(node=self)
        self.listener=TransformListener(self.tf,self)
        self.marker_pub=self.create_publisher(MarkerArray,WAYPOINTS,latch())
        self.path_pub=self.create_publisher(RosPath,ACTUAL,latch())
        self.target_pub=self.create_publisher(PoseStamped,TARGET,latch())
        self.create_subscription(String,STATUS,self.on_status,latch())
        self.create_timer(1/self.sample_hz,self.tick)
        self.create_timer(1.0,self.publish_markers)
        self.publish_path()
        self.publish_markers()
        self.get_logger().info(f'Capture ready, mode={self.mode}. No motion is issued.')

    def on_status(self,msg):
        try:
            data=parse_snapshot(json.loads(msg.data),FRAME)
        except (ValueError,TypeError,KeyError) as exc:
            self.get_logger().warn(f'Ignore invalid patrol snapshot: {exc}',
                                   throttle_duration_sec=5.0)
            return
        if data['mission_id']!=self.mission_id:
            self.mission_id=data['mission_id']
            # Start a new trace for a new patrol, even after a previous run.
            self.path.poses.clear()
            self.previous=None
            self.limit_warned=False
            self.publish_path()
        self.points=data['points']
        self.phase=data['phase']
        self.active_index=data['active_index']
        if self.phase in TERMINAL:
            if self.recording:
                self.sample_pose()
            self.recording=False
            self.publish_path()
            self.get_logger().info(f'Patrol capture terminal phase={self.phase}; trace retained')
        else:
            self.recording=self.phase=='running'
        self.publish_markers()

    def base_marker(self,index,ns,kind,color):
        m=Marker()
        m.header.frame_id=FRAME
        m.header.stamp=self.get_clock().now().to_msg()
        m.ns=ns
        m.id=index
        m.type=kind
        m.action=Marker.ADD
        m.pose.orientation.w=1.0
        m.color.r,m.color.g,m.color.b,m.color.a=color
        return m

    @staticmethod
    def place(m,p,z):
        m.pose.position.x=p['x_m']
        m.pose.position.y=p['y_m']
        m.pose.position.z=z

    def publish_markers(self):
        out=MarkerArray()
        clear=Marker()
        clear.header.frame_id=FRAME
        clear.action=Marker.DELETEALL
        out.markers.append(clear)
        for i,p in enumerate(self.points):
            color=COLORS.get(p['status'],COLORS['pending'])
            dot=self.base_marker(i,'waypoint',Marker.SPHERE,color)
            self.place(dot,p,.09)
            dot.scale.x=dot.scale.y=.24
            dot.scale.z=.12
            out.markers.append(dot)
            arrow=self.base_marker(i,'heading',Marker.ARROW,color)
            self.place(arrow,p,.16)
            yaw=math.radians(p['yaw_deg'])
            arrow.pose.orientation.z=math.sin(yaw/2)
            arrow.pose.orientation.w=math.cos(yaw/2)
            arrow.scale.x,arrow.scale.y,arrow.scale.z=.48,.12,.10
            out.markers.append(arrow)
            label=self.base_marker(i,'name',Marker.TEXT_VIEW_FACING,(.12,.12,.12,1.))
            self.place(label,p,.35)
            label.pose.position.y += -.28 if p['yaw_deg']>0 else .28
            label.scale.z=.18
            label.text=f'{i+1} {p["name"]}'
            out.markers.append(label)
            if i==self.active_index:
                ring=self.base_marker(i,'active_target',Marker.CYLINDER,(.10,.35,1.,.22))
                self.place(ring,p,.02)
                ring.scale.x=ring.scale.y=.6
                ring.scale.z=.025
                out.markers.append(ring)
                target=PoseStamped()
                target.header=arrow.header
                target.pose.position.x=p['x_m']
                target.pose.position.y=p['y_m']
                target.pose.orientation.z=arrow.pose.orientation.z
                target.pose.orientation.w=arrow.pose.orientation.w
                self.target_pub.publish(target)
        if self.points:
            done=sum(p['status']=='reached' for p in self.points)
            failed=sum(p['status'] in ('skipped','aborted') for p in self.points)
            summary=self.base_marker(0,'summary',Marker.TEXT_VIEW_FACING,(.10,.10,.10,1.))
            summary.pose.position.x=sum(p['x_m'] for p in self.points)/len(self.points)
            summary.pose.position.y=max(p['y_m'] for p in self.points)+.62
            summary.pose.position.z=.5
            summary.scale.z=.23
            summary.text=f'{self.phase.upper()} | Reached {done}/{len(self.points)} | Failed {failed}'
            out.markers.append(summary)
        self.marker_pub.publish(out)

    def publish_path(self):
        self.path.header.stamp=self.get_clock().now().to_msg()
        self.path_pub.publish(self.path)

    def sample_pose(self):
        if len(self.path.poses)>=self.max_points:
            if not self.limit_warned:
                self.get_logger().warn('Capture trace reached max_points; further samples omitted')
                self.limit_warned=True
            return
        try:
            tf=self.tf.lookup_transform(FRAME,'base_link',Time())
        except TransformException:
            return  # TF may not yet exist during initial localization
        stamp=Time.from_msg(tf.header.stamp).nanoseconds
        now=self.get_clock().now().nanoseconds
        if now<=0 or stamp<=0 or now-stamp>self.stale_ns:
            return
        pos=tf.transform.translation
        point=(pos.x,pos.y)
        if not should_sample(self.previous,point,self.min_translation):
            return
        pose=PoseStamped()
        pose.header=tf.header
        pose.pose.position.x,pose.pose.position.y=point
        pose.pose.orientation=tf.transform.rotation
        self.path.poses.append(pose)
        self.previous=point
        self.publish_path()

    def tick(self):
        if self.recording:
            self.sample_pose()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--points',type=Path,required=True)
    ap.add_argument('--config',type=Path,required=True)
    ap.add_argument('--mode',choices=('navigation','slam'),required=True)
    a=ap.parse_args()
    rclpy.init(args=[])
    node=None
    try:
        node=PatrolVisualizer(a,yaml.safe_load(a.config.read_text()))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
