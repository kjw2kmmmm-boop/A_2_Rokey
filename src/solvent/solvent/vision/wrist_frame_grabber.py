"""
손목 카메라에서 '지금부터 찍힌' RGB·깊이 한 짝을 받아 온다. 노드가 아니라 다른 노드가 가져다 쓰는 도우미다.

받을 때만 구독하고 끝나면 끊는다. 부르는 쪽은 MultiThreadedExecutor 의 작업 스레드여야 한다 (기다리는 동안 콜백이 돈다).
구독: /rgb, /depth (sensor_msgs/Image), /camera_info (sensor_msgs/CameraInfo). 이름은 부르는 쪽 파라미터
"""
from collections import deque
import threading
import time
from typing import Callable, Optional

from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from solvent.vision.wrist_inspector_node import depth_to_meters

FRAME_QUEUE = 10
POLL_SEC = 0.02
# 카메라 시각과 노드 시계가 이보다 다르면 (Isaac 을 멈췄다 다시 시작) 찍힌 시각 대신 받은 시각만 본다
CLOCK_SKEW_SEC = 5.0


class WristFrameGrabber:
    """새 영상 한 짝 받기."""

    def __init__(self, node, color_topic: str, depth_topic: str, info_topic: str, sync_tolerance_sec: float):
        """node: 구독을 만들 노드, sync_tolerance_sec: RGB 와 깊이의 찍힌 시각 차이 한계 (s)."""
        self._node = node
        self._topics = (color_topic, depth_topic, info_topic)
        self._tolerance_ns = sync_tolerance_sec * 1e9
        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._color, self._depth = deque(maxlen=FRAME_QUEUE), deque(maxlen=FRAME_QUEUE)
        self._info: Optional[CameraInfo] = None

    def grab(self, timeout_sec: float, checkpoint: Callable[[], None]) -> tuple:
        """
        (rgb HxWx3 uint8, 깊이 HxW m, 내부 파라미터 3x3). 시간 안에 없으면 TimeoutError, 형식이 다르면 ValueError.

        checkpoint: 기다리는 동안 부르는 함수 (취소되면 예외를 던진다).
        """
        with self._lock:
            self._color.clear()
            self._depth.clear()
            self._info = None
        asked_ns = self._node.get_clock().now().nanoseconds
        group = ReentrantCallbackGroup()
        subscriptions = [self._node.create_subscription(kind, topic, callback, qos_profile_sensor_data,
                                                        callback_group=group)
                         for kind, topic, callback in zip((Image, Image, CameraInfo), self._topics,
                                                          (self._on_color, self._on_depth, self._on_info))]
        deadline = time.monotonic() + timeout_sec
        try:
            while True:
                checkpoint()
                found = self._pair(asked_ns)
                if found is not None:
                    return self._decode(*found)
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{timeout_sec:.0f}초 안에 새 손목 카메라 영상이 없음 ({", ".join(self._topics)})')
                time.sleep(POLL_SEC)
        finally:
            for subscription in subscriptions:
                self._node.destroy_subscription(subscription)

    def _on_color(self, msg: Image) -> None:
        with self._lock:
            self._color.append(msg)

    def _on_depth(self, msg: Image) -> None:
        with self._lock:
            self._depth.append(msg)

    def _on_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._info = msg

    def _pair(self, asked_ns: int) -> Optional[tuple]:
        """요청 뒤에 찍힌 가장 최근 짝 (color, depth, info)."""
        with self._lock:
            if self._info is None:
                return None
            for color in reversed(self._color):
                stamp = Time.from_msg(color.header.stamp).nanoseconds
                if -CLOCK_SKEW_SEC * 1e9 < stamp - asked_ns <= 0:
                    continue
                for depth in reversed(self._depth):
                    if abs(Time.from_msg(depth.header.stamp).nanoseconds - stamp) <= self._tolerance_ns:
                        return color, depth, self._info
        return None

    def _decode(self, color: Image, depth: Image, info: CameraInfo) -> tuple:
        if (info.width, info.height) != (color.width, color.height):
            raise ValueError(f'camera_info 크기 {info.width}x{info.height} 가 영상 {color.width}x{color.height} 와 다름')
        try:
            rgb = self._bridge.imgmsg_to_cv2(color, desired_encoding='rgb8')
            depth_m = depth_to_meters(self._bridge.imgmsg_to_cv2(depth, 'passthrough'), depth.encoding)
        except CvBridgeError as error:
            raise ValueError(f'영상 형식을 읽지 못함: {error}') from error
        return rgb, depth_m, np.array(info.k, float).reshape(3, 3)
