"""Check live sensor streams and actual TF before Nav2 is launched."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

TOPICS = {"/odom": Odometry, "/clock": Clock, "/scan": LaserScan,
          "/sim/leak_state": String,
          **{f"/cctv/{name}/image_raw": Image for name in ("nw", "ne", "sw", "se")}}


def main():
    rclpy.init()
    node = Node("spill_play_preflight")
    seen = {}
    subs = [
        node.create_subscription(kind, topic,
            lambda msg, name=topic: seen.__setitem__(name, time.monotonic()),
            qos_profile_sensor_data)
        for topic, kind in TOPICS.items()
    ]
    tf = Buffer()
    listener = TransformListener(tf, node)
    deadline = time.monotonic() + 90
    missing = list(TOPICS)
    ok_tf = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.monotonic()
            missing = [t for t in TOPICS if now-seen.get(t, 0) > 5]
            ok_tf = tf.can_transform("odom", "base_link", Time())
            conflicting = {"controller_server", "planner_server", "ridgeback_drive", "leak_detector",
                           "leak_scenario", "spill_avoidance_demo"} & set(node.get_node_names())
            if conflicting:
                print(f"Stop other ROS navigation nodes: {sorted(conflicting)}", flush=True)
                return 2
            duplicate = [t for t in TOPICS
                         if node.count_publishers(t) > 1]
            if duplicate:
                print(f"Duplicate publishers: {duplicate}; stop other simulations", flush=True)
                return 2
            if not missing and ok_tf:
                print("PASS: live Isaac streams and odom -> base_link TF", flush=True)
                return 0
        print(f"Preflight failed: missing/stale={missing}, odom TF={ok_tf}", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
