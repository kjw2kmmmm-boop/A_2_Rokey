"""
원격 Isaac Sim(`ibc_defect_synth_remote.py`)이 보내는 IBC 불량 합성 영상과 정답 라벨을 수신해 zip을 생성하는 노드.

역할:
    `/ibc_synth/image_raw` 와 `/ibc_synth/label_meta` 를 받아 train/val 분할된 YOLO11-seg 데이터셋,
    클래스별 색상 폴리곤 검수 이미지(`preview/`), 그리고 Colab 업로드용 `ibc_defect_dataset.zip`을 자동 완성한다.

구독:
    /ibc_synth/image_raw    sensor_msgs/Image    합성 스튜디오 카메라 RGB 영상
    /ibc_synth/label_meta   std_msgs/String      3D 투영으로 자동 생성된 YOLO 폴리곤 JSON

발행 / 서비스 / 액션:
    없음

파라미터 (CLI 인자):
    --max-samples, --out-dir, --val-ratio
"""
import argparse
import json
from pathlib import Path
import shutil
import time
from typing import Dict, List, Optional
import zipfile

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import String

IMAGE_TOPIC = '/ibc_synth/image_raw'
META_TOPIC = '/ibc_synth/label_meta'

CLASS_COLORS_BGR: Dict[int, tuple] = {
    0: (0, 215, 255),   # yellowing: 노란색
    1: (40, 180, 40),   # stain: 초록색
    2: (50, 60, 245),   # dent: 빨간색
}
CLASS_LABELS: Dict[int, str] = {0: 'yellowing', 1: 'stain', 2: 'dent'}


def draw_yolo_preview(bgr: np.ndarray, yolo_lines: List[str]) -> np.ndarray:
    """이미지에 클래스별 색상 폴리곤 테두리와 이름을 그려 검수용 이미지를 반환한다."""
    vis = bgr.copy()
    h, w = vis.shape[:2]
    for line in yolo_lines:
        parts = line.strip().split()
        if len(parts) < 7:
            continue
        cls_id = int(parts[0])
        coords = [float(x) for x in parts[1:]]
        pts = np.array(
            [[int(round(coords[i] * w)), int(round(coords[i + 1] * h))]
             for i in range(0, len(coords), 2)],
            dtype=np.int32,
        )
        color = CLASS_COLORS_BGR.get(cls_id, (255, 255, 0))
        cv2.polylines(vis, [pts], isClosed=True, color=color, thickness=2)
        tx, ty = int(pts[0][0]), max(20, int(pts[0][1]) - 6)
        cv2.putText(
            vis,
            CLASS_LABELS.get(cls_id, str(cls_id)),
            (tx, ty),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2,
        )
    return vis


def choose_split(mode: str, mode_counts: Dict[str, int], val_every: int) -> str:
    """
    이번 샘플을 'train' 이나 'val' 로 보낸다. 종류(mode)마다 따로 세어 val_every 장에 한 장을 val 로 보낸다.

    전체 순번으로 나누면 종류가 도는 주기와 겹쳐 val 이 한 종류로만 찬다. mode_counts 를 갱신한다.
    """
    mode_counts[mode] = mode_counts.get(mode, 0) + 1
    return 'val' if mode_counts[mode] % val_every == 0 else 'train'


def finalize_defect_dataset_zip(out_root: Path) -> Path:
    """수집된 dataset 폴더에 dataset.yaml을 기록하고 ibc_defect_dataset.zip으로 압축한다."""
    dataset_dir = out_root / 'dataset'
    yaml_text = (
        'path: /content/ibc_defect_dataset\n'
        'train: images/train\n'
        'val: images/val\n'
        'names:\n'
        '  0: yellowing\n'
        '  1: stain\n'
        '  2: dent\n'
    )
    (dataset_dir / 'dataset.yaml').write_text(yaml_text, encoding='utf-8')

    zip_path = out_root / 'ibc_defect_dataset.zip'
    if zip_path.exists():
        zip_path.unlink()
    with zipfile.ZipFile(zip_path, 'w', compression=zipfile.ZIP_DEFLATED) as zf:
        for fp in sorted(dataset_dir.rglob('*')):
            if fp.is_file():
                zf.write(fp, arcname=fp.relative_to(dataset_dir))
    return zip_path


class IBCDefectReceiverNode(Node):
    """원격 합성 스튜디오의 영상과 3D 투영 라벨을 짝맞춰 저장하는 노드."""

    def __init__(self, out_root: Path, max_samples: int, val_ratio: float) -> None:
        """구독 토픽과 출력 디렉토리를 초기화한다."""
        super().__init__('ibc_defect_receiver')
        self.out_root = out_root
        self.max_samples = max_samples
        self.val_every = max(2, int(round(1.0 / max(val_ratio, 0.05))))
        self.bridge = CvBridge()

        self.dataset_dir = out_root / 'dataset'
        self.preview_dir = out_root / 'preview'
        if self.dataset_dir.exists():
            shutil.rmtree(self.dataset_dir)
        if self.preview_dir.exists():
            shutil.rmtree(self.preview_dir)

        for split in ('train', 'val'):
            (self.dataset_dir / 'images' / split).mkdir(parents=True, exist_ok=True)
            (self.dataset_dir / 'labels' / split).mkdir(parents=True, exist_ok=True)
        self.preview_dir.mkdir(parents=True, exist_ok=True)

        self.latest_bgr: Optional[np.ndarray] = None
        self.pending_meta: Optional[dict] = None
        self.saved_count = 0
        self.mode_counts: Dict[str, int] = {}
        self.preview_count = 0
        self.last_sample_id = -1
        self.started_sec = time.monotonic()
        self.warned = False

        self.create_subscription(Image, IMAGE_TOPIC, self._on_image, qos_profile_sensor_data)
        self.create_subscription(String, META_TOPIC, self._on_meta, 10)
        self.get_logger().info(
            f'IBC 합성 데이터 수신 대기 중... (목표 {max_samples}장 -> {out_root})'
        )

    def _on_image(self, msg: Image) -> None:
        """최신 프레임을 갱신하고 대기 중인 라벨 메타가 있으면 즉시 쌍으로 저장한다."""
        self.latest_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.pending_meta is not None:
            meta = self.pending_meta
            self.pending_meta = None
            self._save_pair(self.latest_bgr, meta)

    def _on_meta(self, msg: String) -> None:
        """새 샘플 라벨 메타가 도착하면 다음 프레임과 매칭해 저장한다."""
        if self.saved_count >= self.max_samples:
            return
        data = json.loads(msg.data)
        sid = int(data.get('sample_id', -1))
        if sid == self.last_sample_id:
            return
        self.last_sample_id = sid
        self.pending_meta = data

    def _save_pair(self, bgr: np.ndarray, meta: dict) -> None:
        """이미지와 YOLO 폴리곤 라벨(.txt) 및 검수 프리뷰를 디스크에 기록한다."""
        if self.saved_count >= self.max_samples:
            return
        self.saved_count += 1
        idx = self.saved_count
        mode = str(meta.get('mode', 'sample'))
        yolo_lines: List[str] = list(meta.get('yolo_lines', []))

        split = choose_split(mode, self.mode_counts, self.val_every)
        stem = f'{idx:04d}_{mode}'
        img_path = self.dataset_dir / 'images' / split / f'{stem}.png'
        lbl_path = self.dataset_dir / 'labels' / split / f'{stem}.txt'

        cv2.imwrite(str(img_path), bgr)
        lbl_path.write_text(
            '\n'.join(yolo_lines) + ('\n' if yolo_lines else ''), encoding='utf-8'
        )

        if yolo_lines and self.preview_count < 24:
            self.preview_count += 1
            vis = draw_yolo_preview(bgr, yolo_lines)
            cv2.imwrite(str(self.preview_dir / f'preview_{stem}.jpg'), vis)

        self.get_logger().info(
            f'[{idx}/{self.max_samples}] mode={mode:9s} 라벨={len(yolo_lines)}개 저장 완료'
        )

    def check_warning(self) -> None:
        """4초 이상 토픽이 안 오면 원격 스크립트 실행 여부를 안내한다."""
        elapsed = time.monotonic() - self.started_sec
        if not self.warned and self.saved_count == 0 and elapsed > 4.0:
            self.warned = True
            self.get_logger().warn(
                '아직 합성 토픽이 오지 않습니다. VS Code에서 `ibc_defect_synth_remote.py`를 '
                '[Isaac Sim: Run Remotely] 로 실행하고 ▶ Play 를 눌렀는지 확인하세요.'
            )


def main(args: List[str] = None) -> None:
    """수신 노드를 실행하고 목표 장수 도달 시 zip을 압축한 뒤 종료한다."""
    default_out = Path.home() / 'ibc_defect_dataset'
    parser = argparse.ArgumentParser(description='IBC 불량 합성 데이터 ROS 2 수신 및 zip 생성기')
    parser.add_argument('--max-samples', type=int, default=200, help='수집할 총 샘플 장수')
    parser.add_argument('--out-dir', default=str(default_out), help='저장 폴더')
    parser.add_argument('--val-ratio', type=float, default=0.2, help='검증 데이터 비율')
    parsed = parser.parse_args(args)

    out_root = Path(parsed.out_dir)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = IBCDefectReceiverNode(out_root, parsed.max_samples, parsed.val_ratio)
    try:
        while rclpy.ok() and node.saved_count < parsed.max_samples:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.check_warning()
    except KeyboardInterrupt:
        node.get_logger().info('사용자 중지(Ctrl+C): 현재까지 받은 샘플로 zip을 생성합니다.')
    finally:
        if node.saved_count > 0:
            zip_path = finalize_defect_dataset_zip(out_root)
            node.get_logger().info(f'[완료] Colab 업로드용 압축 완료: {zip_path}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
