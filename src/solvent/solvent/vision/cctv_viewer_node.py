"""4개 CCTV ROS 2 Image 토픽을 구독해 OpenCV 2x2 그리드로 표시하는 노드."""

from typing import Dict

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from solvent.vision.cctv_processor import compose_cctv_grid


class CctvViewerNode(Node):
    """네 모서리 CCTV 토픽을 구독해 OpenCV 창으로 출력하는 ROS 2 노드."""

    def __init__(self) -> None:
        super().__init__("cctv_viewer_node")
        self.declare_parameter("tile_width", 640)
        self.declare_parameter("tile_height", 360)

        self._tile_size = (
            int(self.get_parameter("tile_width").value),
            int(self.get_parameter("tile_height").value),
        )
        self._bridge = CvBridge()
        self._frames: Dict[str, np.ndarray] = {}
        self._should_quit = False

        topics = {
            "NW": "/cctv/nw/image_raw",
            "NE": "/cctv/ne/image_raw",
            "SW": "/cctv/sw/image_raw",
            "SE": "/cctv/se/image_raw",
        }

        for key, topic in topics.items():
            self.create_subscription(
                Image,
                topic,
                lambda msg, cam_key=key: self._image_callback(cam_key, msg),
                qos_profile_sensor_data,
            )
            self.get_logger().info(f"구독 시작: {topic}")

        self._timer = self.create_timer(1.0 / 30.0, self._render_callback)

    def _image_callback(self, cam_key: str, msg: Image) -> None:
        try:
            self._frames[cam_key] = self._bridge.imgmsg_to_cv2(
                msg, desired_encoding="bgr8"
            )
        except Exception as exc:
            self.get_logger().warn(f"[{cam_key}] 이미지 변환 실패: {exc}")

    def _render_callback(self) -> None:
        if self._should_quit:
            return
        grid = compose_cctv_grid(self._frames, tile_size=self._tile_size)
        cv2.imshow("Solvent Facility - ROS 2 4x CCTV (Press 'q' to quit)", grid)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            self._should_quit = True
            rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CctvViewerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
