#!/usr/bin/env python3
"""ROS 2 Jazzy mission; run in GPU PC ROS terminal, not Isaac Script Editor."""
import argparse
import math
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException


from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import yaml
from .navigation_client import Mission, AttemptFailed

def main():
    parser = argparse.ArgumentParser(description='Solvent facility V2: six storage IBC inspection poses (without camera)')
    parser.add_argument('--points', type=Path, default=None)
    parser.add_argument('--execute', action='store_true', help='Confirm map and route before enabling motion')
    parser.add_argument('--capture-status', action='store_true',
                        help='Publish read-only status snapshots for RViz capture')
    parser.add_argument('--limit', type=int, default=1)
    parser.add_argument('--timeout', type=float, default=25.0, help='Wall seconds per Spin or NavigateToPose action')
    parser.add_argument('--spin-timeout', type=int, default=30, help='Sim seconds for Spin action (physical AMR may need longer)')
    parser.add_argument('--attempts', type=int, default=3, help='Maximum full attempts per inspection point (including first)')
    parser.add_argument('--max-recoveries', type=int, default=2, help='Cancel a navigation action after this many Nav2 recoveries')
    parser.add_argument('--workspace', type=Path, default=Path.cwd())
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--mode', choices=('navigation','slam'), default='navigation')
    args, ros_args = parser.parse_known_args()
    if args.points is None:
        args.points = (
            Path(get_package_share_directory('solvent'))
            / 'config' / 'patrol_points.yaml'
        )
    elif not args.points.is_absolute():
        args.points = args.workspace / args.points
    rows = yaml.safe_load(args.points.read_text())['points']
    POINTS = [(r['name'], float(r['x_m']), float(r['y_m']), float(r['yaw_deg'])) for r in rows]
    if not 1 <= args.limit <= len(POINTS) or not all(math.isfinite(v) for _, *values in POINTS for v in values):
        parser.error('Invalid points or limit')
    for p in POINTS[:args.limit]:
        print(p, flush=True)
    if not args.execute:
        print('Preview only; no motion. Use --execute after checking RViz.')
        return 0
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be positive and finite')
    if args.spin_timeout < 1:parser.error('--spin-timeout must be positive')
    if args.attempts < 1 or args.max_recoveries < 1:
        parser.error('--attempts and --max-recoveries must be positive')
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    capture = None
    phase = 'failed'
    reason = ''
    try:
        node = Mission(args)
        if args.capture_status:
            try:
                from .patrol_capture_status import CaptureReporter
                capture = CaptureReporter(node, POINTS[:args.limit], args.map_frame)
            except Exception as exc:
                node.get_logger().warn(f'Capture telemetry unavailable: {exc}')
        node.ready()
        if capture:
            capture.emit('begin')
        reached = []
        skipped = []
        for index, (name, x, y, yaw_deg) in enumerate(POINTS[:args.limit]):
            target = math.radians(yaw_deg)
            correction = False
            last_reason = ''
            for attempt in range(1, args.attempts + 1):
                node.get_logger().info(f'[ATTEMPT] {name} {attempt}/{args.attempts}')
                if capture:
                    capture.emit('attempt', index, attempt)
                try:
                    cx, cy, _ = node.pose()
                    dx, dy = x-cx, y-cy
                    if correction:
                        # The original final-pose correction counts as one attempt.
                        node.navigate(x, y, target)
                        node.settle()
                    else:
                        if math.hypot(dx, dy) > 0.12:
                            travel = math.atan2(dy, dx)
                            node.rotate(travel)
                            node.navigate(x, y, travel)
                        node.settle()
                        node.rotate(target, strict=False)
                    if not node.check_final(name, x, y, target):
                        correction = True
                        raise AttemptFailed('final pose outside tolerance')
                    cx, cy, heading = node.pose()
                    reached.append(name)
                    if capture:
                        capture.emit('reached', index, (cx, cy, heading))
                    node.get_logger().info(f'[REACHED] {name}: ({cx:.2f}, {cy:.2f}), yaw={math.degrees(heading):.1f} deg, {datetime.now().isoformat(timespec="seconds")}')
                    break
                except AttemptFailed as exc:
                    last_reason = str(exc)
                    # All expected action failures must be terminal. Recheck
                    # stationary odometry before retrying or skipping a point.
                    if node.goal_handle is not None or node.goal_future is not None:
                        raise RuntimeError('Previous goal not confirmed terminal') from exc
                    node.settle()
                    if attempt < args.attempts:
                        node.get_logger().warn(f'[RETRY] {name}: {last_reason}')
                        if capture:
                            capture.emit('retry', index, last_reason)
            else:
                skipped.append((name, last_reason))
                if capture:
                    capture.emit('skipped', index, last_reason)
                node.get_logger().warn(f'[SKIP] {name}: {args.attempts} attempts failed; {last_reason}. Moving to next inspection point.')
        print(f'Patrol finished: reached={len(reached)}, skipped={len(skipped)}', flush=True)
        print('Reached:', ', '.join(reached) or '-', flush=True)
        for name, reason in skipped:
            print(f'  SKIP {name}: {reason}', flush=True)
        phase = 'finished_with_skips' if skipped else 'finished'
        return 2 if skipped else 0
    except KeyboardInterrupt:
        phase, reason = 'interrupted', 'KeyboardInterrupt'
        print('Patrol interrupted.', flush=True)
        return 130
    except Exception as exc:
        phase, reason = 'failed', str(exc)
        print(f'Patrol failed: {exc}', flush=True)
        return 1
    finally:
        if node is not None:
            node.cancel()
            if capture:
                capture.emit('finish', phase, reason)
                capture.flush()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    raise SystemExit(main())

