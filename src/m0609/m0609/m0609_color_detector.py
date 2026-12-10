"""ROS2 색상 감지 노드 (PC B)

- `/rgb` (`sensor_msgs/msg/Image`) 구독
- HSV 색상 영역 분석으로 파랑(1) / 초록(2) / 미감지(0) 판별
- `/color_id` (`std_msgs/msg/Int32`) 발행

실행:
    ros_set
    source ~/cobot3_ws/install/setup.bash
    ros2 run m0609 m0609_color_detector
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

MIN_AREA_THRESHOLD = 300


class ColorDetectorNode(Node):
    """손목 카메라 /rgb 영상을 받아 파랑(1)/초록(2)을 판별해 /color_id를 발행하는 노드"""

    def __init__(self):
        super().__init__("color_detector_node")
        self.bridge = CvBridge()
        self.rgb_sub = self.create_subscription(
            Image, "/rgb", self.image_callback, 10
        )
        self.color_pub = self.create_publisher(Int32, "/color_id", 10)
        self.get_logger().info("color_detector_node 시작 (/rgb 대기 중...)")

    def image_callback(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"이미지 변환 실패: {e}")
            return

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        # 파랑 HSV 범위 (OpenCV H: 0~179)
        blue_mask = cv2.inRange(hsv, np.array([100, 100, 50]), np.array([135, 255, 255]))
        # 초록 HSV 범위
        green_mask = cv2.inRange(hsv, np.array([35, 80, 50]), np.array([85, 255, 255]))

        blue_area = int(cv2.countNonZero(blue_mask))
        green_area = int(cv2.countNonZero(green_mask))

        if blue_area >= green_area and blue_area >= MIN_AREA_THRESHOLD:
            color_id = 1
            label = "파랑 -> Place 1"
        elif green_area > blue_area and green_area >= MIN_AREA_THRESHOLD:
            color_id = 2
            label = "초록 -> Place 2"
        else:
            color_id = 0
            label = "미감지"

        out_msg = Int32()
        out_msg.data = color_id
        self.color_pub.publish(out_msg)

        self.get_logger().info(
            f"color_id = {color_id} ({label})  blue_area={blue_area}  green_area={green_area}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
