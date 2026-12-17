"""
Isaac Sim ROS 2 카메라 토픽을 구독해 YOLO11n-seg 학습용 이미지를 자동 저장하는 캡처 노드.

역할:
    모드(reference / leak / normal)에 따라 카메라 영상을 지정 간격·장수만큼 PNG로 저장하고 자동 종료한다.
    로봇이나 밸브를 제어하지 않는 읽기 전용 데이터 수집 노드다.

구독:
    /cctv/nw/image_raw   sensor_msgs/Image   북서 CCTV (qos: sensor data)
    /cctv/ne/image_raw   sensor_msgs/Image   북동 CCTV (qos: sensor data)
    /cctv/sw/image_raw   sensor_msgs/Image   남서 CCTV (qos: sensor data)
    /cctv/se/image_raw   sensor_msgs/Image   남동 CCTV (qos: sensor data)
    /rgb                 sensor_msgs/Image   손목 카메라 (--include-wrist 사용 시)

발행 / 서비스 / 액션:
    없음

파라미터 (CLI 인자):
    --mode {reference,leak,normal}, --out-dir, --interval-sec, --max-per-camera, --include-wrist
"""
import argparse
from datetime import datetime
from pathlib import Path
import time
from typing import Dict, List, Tuple

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

DEFAULT_CAMERAS: List[Tuple[str, str]] = [
    ('nw', '/cctv/nw/image_raw'),
    ('ne', '/cctv/ne/image_raw'),
    ('sw', '/cctv/sw/image_raw'),
    ('se', '/cctv/se/image_raw'),
]
WRIST_CAMERA: Tuple[str, str] = ('wrist', '/rgb')
NO_IMAGE_WARN_SEC = 4.0


class LeakDatasetCaptureNode(Node):
    """다중 카메라 토픽을 구독해 지정 간격·장수만큼 PNG로 저장하는 노드."""

    def __init__(
        self,
        mode: str,
        out_root: Path,
        cameras: List[Tuple[str, str]],
        interval_sec: float,
        target_count: int,
    ) -> None:
        """캡처 대상 카메라 구독과 저장 폴더를 초기화한다."""
        super().__init__('leak_dataset_capture')
        self.mode = mode
        self.out_root = out_root
        self.cameras = cameras
        self.interval_sec = interval_sec
        self.target_count = target_count
        self.bridge = CvBridge()
        self.saved_counts: Dict[str, int] = {cam_id: 0 for cam_id, _ in cameras}
        self.last_saved_sec: Dict[str, float] = {cam_id: 0.0 for cam_id, _ in cameras}
        self.session_tag = datetime.now().strftime('%H%M%S')
        self.started_monotonic = time.monotonic()
        self.warned_no_msg = False

        for cam_id, topic in cameras:
            if mode == 'reference':
                (out_root / 'reference').mkdir(parents=True, exist_ok=True)
            else:
                (out_root / mode / cam_id).mkdir(parents=True, exist_ok=True)

            self.create_subscription(
                Image,
                topic,
                lambda msg, cid=cam_id: self._on_image(cid, msg),
                qos_profile_sensor_data,
            )
            self.get_logger().info(f'[cam={cam_id}] 구독 시작: {topic} (목표 {target_count}장)')

    def _on_image(self, cam_id: str, msg: Image) -> None:
        """카메라 콜백: 저장 주기가 되면 BGR PNG로 기록한다."""
        if self.saved_counts[cam_id] >= self.target_count:
            return

        now = time.monotonic()
        if (now - self.last_saved_sec[cam_id]) < self.interval_sec:
            return

        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.last_saved_sec[cam_id] = now
        self.saved_counts[cam_id] += 1
        idx = self.saved_counts[cam_id]

        if self.mode == 'reference':
            save_path = self.out_root / 'reference' / f'{cam_id}.png'
        else:
            filename = f'{cam_id}_{self.session_tag}_{idx:04d}.png'
            save_path = self.out_root / self.mode / cam_id / filename

        cv2.imwrite(str(save_path), bgr)
        total_done = sum(self.saved_counts.values())
        total_goal = self.target_count * len(self.cameras)
        self.get_logger().info(
            f'[mode={self.mode}][cam={cam_id}] 저장 ({idx}/{self.target_count}) '
            f'전체 {total_done}/{total_goal} -> {save_path.name}'
        )

    def is_all_done(self) -> bool:
        """모든 카메라가 목표 장수를 채웠는지 반환한다."""
        return all(cnt >= self.target_count for cnt in self.saved_counts.values())

    def check_waiting_warning(self) -> None:
        """일정 시간 동안 영상이 한 장도 안 들어오면 안내 경고를 남긴다."""
        if self.warned_no_msg:
            return
        elapsed = time.monotonic() - self.started_monotonic
        if sum(self.saved_counts.values()) == 0 and elapsed > NO_IMAGE_WARN_SEC:
            self.warned_no_msg = True
            self.get_logger().warn(
                '카메라 영상이 들어오지 않고 있습니다. '
                'Isaac Sim Play(▶) 및 ROS 2 브리지 실행 여부를 확인하세요.'
            )


def parse_args(argv: List[str] = None) -> argparse.Namespace:
    """커맨드라인 인자를 파싱한다."""
    default_out = Path.home() / 'ai_leak_dataset' / 'raw_data'
    parser = argparse.ArgumentParser(description='Isaac Sim ROS 2 카메라 자동 이미지 캡처기')
    parser.add_argument(
        '--mode',
        required=True,
        choices=['reference', 'leak', 'normal'],
        help='reference(기준 배경 1장), leak(누출 연사), normal(정상/로봇 연사)',
    )
    parser.add_argument('--out-dir', default=str(default_out), help='저장 루트 폴더')
    parser.add_argument('--interval-sec', type=float, default=0.5, help='저장 간격 (초)')
    parser.add_argument('--max-per-camera', type=int, default=0, help='카메라당 최대 장수')
    parser.add_argument('--include-wrist', action='store_true', help='손목 카메라(/rgb) 포함')
    return parser.parse_args(argv)


def main(args: List[str] = None) -> None:
    """노드를 실행하고 목표 장수 완료 또는 Ctrl+C 시 안전 종료한다."""
    parsed = parse_args(args)
    default_counts = {'reference': 1, 'leak': 50, 'normal': 20}
    target = (
        parsed.max_per_camera if parsed.max_per_camera > 0 else default_counts[parsed.mode]
    )

    cameras = list(DEFAULT_CAMERAS)
    if parsed.include_wrist:
        cameras.append(WRIST_CAMERA)

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LeakDatasetCaptureNode(
        mode=parsed.mode,
        out_root=Path(parsed.out_dir),
        cameras=cameras,
        interval_sec=parsed.interval_sec,
        target_count=target,
    )
    try:
        while rclpy.ok() and not node.is_all_done():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.check_waiting_warning()
    except KeyboardInterrupt:
        node.get_logger().info('사용자 중지(Ctrl+C): 현재까지 저장된 이미지만 유지하고 종료합니다.')
    finally:
        summary = ', '.join(f'{k}:{v}장' for k, v in node.saved_counts.items())
        node.get_logger().info(f'캡처 종료 ({summary}) -> {parsed.out_dir}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
