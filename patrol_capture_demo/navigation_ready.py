"""Read-only readiness probe: scan, odom, clock, costmaps, map TF and lifecycle/action servers."""
import argparse
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException

from play_config import initial_pose_ok, PHYSICAL_CMD_TOPIC

TOPICS = {"/scan_corrected": LaserScan, "/odom": Odometry,
          "/global_costmap/costmap_raw": Costmap, "/local_costmap/costmap_raw": Costmap}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("navigation", "slam"))
    parser.add_argument("--four-wheel", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Node("patrol_capture_ready", parameter_overrides=[Parameter("use_sim_time", value=True)])
    seen = {}
    subs = [node.create_subscription(kind, topic,
            lambda msg, name=topic: seen.__setitem__(name, time.monotonic()),
            qos_profile_sensor_data) for topic, kind in TOPICS.items()]
    clock_state = {"last": None, "backwards": False, "seen": 0.}
    def clock_cb(msg):
        value = msg.clock.sec * 1000000000 + msg.clock.nanosec
        if clock_state["last"] is not None and value < clock_state["last"]:
            clock_state["backwards"] = True
        clock_state.update(last=value, seen=time.monotonic())
    if args.four_wheel:
        subs.append(node.create_subscription(Clock, "/clock", clock_cb, qos_profile_sensor_data))
    buf = Buffer(node=node)
    listener = TransformListener(buf, node)
    names = ["controller_server", "planner_server", "bt_navigator", "behavior_server"]
    if args.mode == "navigation":
        names += ["amcl", "map_server"]
    if args.four_wheel: names += ["collision_monitor", "velocity_smoother"]
    clients = {name: node.create_client(GetState, f"/{name}/get_state") for name in names}
    actions = [ActionClient(node, NavigateToPose, "/navigate_to_pose"),
               ActionClient(node, Spin, "/spin")]
    states = {}
    futures = {}
    deadline = time.monotonic() + 120.0
    next_poll = next_log = 0.0
    good_since = None
    missing = []
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.monotonic()
            for name, future in list(futures.items()):
                if future.done():
                    result = future.result()
                    states[name] = result.current_state.id if result else None
                    del futures[name]
            if now >= next_poll:
                for name, client in clients.items():
                    if name not in futures and client.service_is_ready():
                        futures[name] = client.call_async(GetState.Request())
                next_poll = now + 1.0
            missing = [t for t in TOPICS if now - seen.get(t, 0) > 5.0]
            missing += [n for n, c in clients.items()
                        if states.get(n) != State.PRIMARY_STATE_ACTIVE or not c.service_is_ready()]
            if not all(a.server_is_ready() for a in actions):
                missing.append("NavigateToPose/Spin")
            if args.four_wheel:
                receivers = [q.node_name for q in node.get_subscriptions_info_by_topic(PHYSICAL_CMD_TOPIC)]
                publishers = [q.node_name for q in node.get_publishers_info_by_topic(PHYSICAL_CMD_TOPIC)]
                if receivers.count("patrol_fourwheel_drive") != 1 or "ridgeback_drive" in node.get_node_names():
                    missing.append(f"single physical subscriber on {PHYSICAL_CMD_TOPIC}: {receivers}")
                if publishers != ["collision_monitor"]:
                    missing.append(f"single Collision Monitor publisher on {PHYSICAL_CMD_TOPIC}: {publishers}")
                for t in ("/clock", "/odom", "/scan", "/map"):
                    endpoints = node.get_publishers_info_by_topic(t)
                    if len(endpoints) != 1:
                        missing.append(f"single {t} publisher: {[q.node_name for q in endpoints]}")
                if clock_state["backwards"]:
                    print("FAIL: /clock moved backwards; check for another simulation/domain conflict", flush=True)
                    return 1
                if now - clock_state["seen"] > 2.:
                    missing.append("live /clock")

            sim_ns = node.get_clock().now().nanoseconds
            if sim_ns <= 0:
                missing.append("clock")
            try:
                tf = buf.lookup_transform("map", "base_link", Time())
                stamp = Time.from_msg(tf.header.stamp).nanoseconds
                if stamp <= 0 or abs(sim_ns - stamp) > 2_000_000_000:
                    missing.append("fresh map TF")
                pose = tf.transform
                q = pose.rotation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                if args.mode == "navigation" and not initial_pose_ok(
                        pose.translation.x, pose.translation.y, yaw):
                    missing.append("initial pose (expected near 1.0, 6.0, 0 rad)")
            except TransformException:
                missing.append("map -> base_link")
            if not missing:
                good_since = now if good_since is None else good_since
                if now - good_since >= 2.0:
                    print("PASS: Nav2 active; live scan, costmaps and map TF", flush=True)
                    return 0
            else:
                good_since = None
            if now >= next_log:
                print(f"Waiting: {missing}", flush=True)
                next_log = now + 3.0
        print(f"FAIL: navigation readiness timeout; missing={missing}", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

