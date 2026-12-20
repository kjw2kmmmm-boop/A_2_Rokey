"""Fail closed if a selected physical patrol DDS domain is already occupied."""
import os
import time
import rclpy
from rclpy.node import Node

def main():
    rclpy.init()
    node=Node("patrol_domain_guard")
    try:
        deadline=time.monotonic()+5.
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.25)
            others=[(name,ns) for name,ns in node.get_node_names_and_namespaces()
                    if (name,ns)!=(node.get_name(),node.get_namespace()) and not name.startswith("_ros2cli_daemon")]
            topics={t:node.count_publishers(t) for t in ("/clock","/scan","/odom","/tf","/map","/cmd_vel","/patrol_fourwheel/cmd_vel") if node.count_publishers(t)}
            if others or topics:
                print(f"FAIL: domain {os.environ.get('ROS_DOMAIN_ID')} occupied: nodes={others}, publishers={topics}",flush=True)
                return 1
        print(f"PASS: no other discovered application nodes in ROS domain {os.environ.get('ROS_DOMAIN_ID')}",flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=="__main__":raise SystemExit(main())
