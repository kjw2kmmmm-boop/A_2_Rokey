#!/usr/bin/env python3
"""
[단독 검증용] 4대 CCTV(/cctv/{nw,ne,sw,se}/image_raw) 수신 및 YOLO(best.pt, imgsz=960) 추론·시각화 스크립트.
- cv_bridge 를 사용하지 않아 ROS 2 Jazzy(numpy 1.26)와 ultralytics venv(numpy 2.x) 간 ABI 충돌이 없다.
- 분리 실행:
    1) /usr/bin/python3 tools/verify_yolo_cctv.py --dump-only --out-dir /tmp/cctv_raw
    2) ~/yolo_env/bin/python tools/verify_yolo_cctv.py --image-dir /tmp/cctv_raw --tag gray
"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WEIGHTS = REPO_ROOT / "runs_gray_yellow" / "train_960_m_v1" / "weights" / "best.pt"
DEFAULT_DATA_YAML = REPO_ROOT / "yolo_spill_dataset_2000" / "data.yaml"
DEFAULT_OUT_ROOT = Path.home() / "yolo_jet_eval_results"

CAMERA_TOPICS: List[Tuple[str, str]] = [
    ("CCTV_NW", "/cctv/nw/image_raw"),
    ("CCTV_NE", "/cctv/ne/image_raw"),
    ("CCTV_SW", "/cctv/sw/image_raw"),
    ("CCTV_SE", "/cctv/se/image_raw"),
]

BOX_PALETTE = [
    (0, 215, 255),
    (255, 190, 60),
    (80, 230, 80),
]


def ros_image_to_bgr(msg) -> np.ndarray:
    """cv_bridge 없이 sensor_msgs/Image 를 BGR uint8 배열로 디코딩한다."""
    enc = (msg.encoding or "rgb8").lower()
    channels = 4 if ("rgba" in enc or "bgra" in enc) else (1 if "mono" in enc else 3)
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    row_bytes = msg.step if msg.step > 0 else msg.width * channels
    img = raw.reshape(msg.height, row_bytes)[:, : msg.width * channels]
    if channels == 1:
        return cv2.cvtColor(img.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
    img = img.reshape(msg.height, msg.width, channels)
    if enc.startswith("rgb"):
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if channels == 4 else cv2.COLOR_RGB2BGR)
    if enc.startswith("bgr"):
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR) if channels == 4 else img.copy()
    return img[:, :, :3].copy()


def capture_four_cctvs_via_ros(timeout_sec: float = 12.0) -> Dict[str, np.ndarray]:
    """ROS 2 토픽에서 4대 CCTV 최신 프레임을 1장씩 수신한다."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    frames: Dict[str, np.ndarray] = {}

    class OneShotGrabber(Node):
        def __init__(self) -> None:
            super().__init__("yolo_cctv_standalone_verifier")
            for cam_name, topic in CAMERA_TOPICS:
                self.create_subscription(
                    Image,
                    topic,
                    lambda msg, c=cam_name: self._on_img(c, msg),
                    qos_profile_sensor_data,
                )

        def _on_img(self, cam_name: str, msg: Image) -> None:
            if cam_name not in frames:
                frames[cam_name] = ros_image_to_bgr(msg)
                self.get_logger().info(
                    f"수신 완료: {cam_name} ({msg.width}x{msg.height}, encoding={msg.encoding})"
                )

    rclpy.init()
    node = OneShotGrabber()
    deadline = time.monotonic() + timeout_sec
    try:
        while rclpy.ok() and len(frames) < len(CAMERA_TOPICS) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    missing = [name for name, _ in CAMERA_TOPICS if name not in frames]
    if missing:
        raise RuntimeError(
            f"시간 초과({timeout_sec}s): 다음 카메라 토픽을 받지 못했습니다: {missing}\n"
            "  -> Isaac Sim이 Play 상태인지, ROS_DOMAIN_ID=109 가 일치하는지 확인하세요."
        )
    return frames


def load_frames_from_dir(folder: Path) -> Dict[str, np.ndarray]:
    """폴더에 저장된 CCTV_{NW,NE,SW,SE}_raw.png 이미지를 읽는다."""
    frames: Dict[str, np.ndarray] = {}
    for cam_name, _ in CAMERA_TOPICS:
        candidates = [folder / f"{cam_name}_raw.png", folder / f"{cam_name}.png", folder / f"{cam_name}_raw.jpg"]
        found = next((p for p in candidates if p.is_file()), None)
        if found is None:
            raise FileNotFoundError(f"{folder} 에서 {cam_name} 이미지를 찾지 못했습니다.")
        img = cv2.imread(str(found), cv2.IMREAD_COLOR)
        if img is None:
            raise RuntimeError(f"이미지 로드 실패: {found}")
        frames[cam_name] = img
    return frames


def draw_predictions(
    bgr: np.ndarray,
    cam_name: str,
    result,
    class_names: Dict[int, str],
    force_label: Optional[str] = None,
) -> Tuple[np.ndarray, List[dict]]:
    """바운딩 박스, 세그멘테이션 마스크, 클래스명, confidence 를 그리고 검출 목록을 반환한다."""
    vis = bgr.copy()
    h, w = vis.shape[:2]
    detections: List[dict] = []

    boxes = result.boxes
    masks = result.masks

    if masks is not None and masks.data is not None and len(boxes) > 0:
        mask_arr = masks.data.cpu().numpy()
        overlay = vis.copy()
        for idx, m in enumerate(mask_arr):
            cls_id = int(boxes.cls[idx].item())
            color = BOX_PALETTE[cls_id % len(BOX_PALETTE)]
            if m.shape[:2] != (h, w):
                m = cv2.resize(m, (w, h), interpolation=cv2.INTER_LINEAR)
            overlay[m > 0.5] = color
        vis = cv2.addWeighted(overlay, 0.35, vis, 0.65, 0.0)

    if boxes is not None and len(boxes) > 0:
        for idx in range(len(boxes)):
            x1, y1, x2, y2 = [int(round(v)) for v in boxes.xyxy[idx].cpu().tolist()]
            conf = float(boxes.conf[idx].item())
            cls_id = int(boxes.cls[idx].item())
            raw_cls_name = class_names.get(cls_id, f"class_{cls_id}")
            disp_name = force_label if force_label else raw_cls_name
            color = BOX_PALETTE[cls_id % len(BOX_PALETTE)]

            cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
            label_text = f"{disp_name} {conf:.2f}"
            (tw, th), _ = cv2.getTextSize(label_text, cv2.FONT_HERSHEY_SIMPLEX, 0.62, 2)
            ty1 = max(0, y1 - th - 10)
            cv2.rectangle(vis, (x1, ty1), (x1 + tw + 10, ty1 + th + 8), color, -1)
            cv2.putText(
                vis,
                label_text,
                (x1 + 5, ty1 + th + 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (15, 15, 15),
                2,
                cv2.LINE_AA,
            )
            detections.append(
                {
                    "class_id": cls_id,
                    "class_name": disp_name,
                    "model_class_name": raw_cls_name,
                    "confidence": round(conf, 4),
                    "bbox_xyxy": [x1, y1, x2, y2],
                }
            )

    max_conf = max((d["confidence"] for d in detections), default=0.0)
    banner = f"{cam_name} | Detections: {len(detections)} | Max Conf: {max_conf:.2f}"
    banner_color = (40, 175, 40) if detections else (70, 70, 70)
    cv2.rectangle(vis, (10, 10), (470, 48), banner_color, -1)
    cv2.putText(
        vis, banner, (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 255), 2, cv2.LINE_AA
    )
    return vis, detections


def main() -> None:
    parser = argparse.ArgumentParser(description="Standalone 4-CCTV YOLO Verifier for demo_final.usda")
    parser.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS, help="best.pt 경로")
    parser.add_argument("--imgsz", type=int, default=960, help="추론 해상도 (기본: 960)")
    parser.add_argument("--conf", type=float, default=0.25, help="최소 confidence 임계값 (기본: 0.25)")
    parser.add_argument("--tag", type=str, default="test", help="결과 폴더 구분 태그 (예: gray, yellow, both)")
    parser.add_argument("--out-dir", type=Path, default=None, help="저장 폴더 경로")
    parser.add_argument("--timeout", type=float, default=12.0, help="ROS 토픽 대기 시간(s)")
    parser.add_argument(
        "--force-label",
        type=str,
        default=None,
        help="표시 클래스명을 고정할 때 지정 (예: chemical_spill). 미지정 시 best.pt 내장 클래스명 사용",
    )
    parser.add_argument(
        "--dump-only",
        action="store_true",
        help="YOLO 추론 없이 ROS 2 토픽에서 4대 원본 이미지만 저장 (Python 환경 분리 시 1단계용)",
    )
    parser.add_argument(
        "--image-dir",
        type=Path,
        default=None,
        help="ROS 2 대신 지정 폴더의 이미지들로 YOLO 추론 수행 (Python 환경 분리 시 2단계용)",
    )
    args = parser.parse_args()

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = args.out_dir or (DEFAULT_OUT_ROOT / f"{stamp}_{args.tag}")
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.image_dir is not None:
        frames = load_frames_from_dir(args.image_dir)
    else:
        frames = capture_four_cctvs_via_ros(timeout_sec=args.timeout)

    for cam_name, img in frames.items():
        cv2.imwrite(str(out_dir / f"{cam_name}_raw.png"), img)

    if args.dump_only:
        print(f"[캡처 완료] 4대 CCTV 원본 저장 완료: {out_dir}")
        return

    if not args.weights.is_file():
        raise FileNotFoundError(f"가중치 파일을 찾을 수 없습니다: {args.weights}")

    from ultralytics import YOLO

    model = YOLO(str(args.weights))
    class_names: Dict[int, str] = dict(model.names)
    print("\n" + "=" * 74)
    print(f"[모델 로드] {args.weights}")
    print(f"[내장 클래스] {class_names} | 추론 해상도(imgsz)={args.imgsz} | conf>={args.conf}")
    if DEFAULT_DATA_YAML.is_file():
        print(f"[참고 data.yaml] {DEFAULT_DATA_YAML}")
    print("=" * 74)

    ordered_names = [name for name, _ in CAMERA_TOPICS]
    ordered_imgs = [frames[name] for name in ordered_names]

    results = model.predict(
        source=ordered_imgs,
        imgsz=args.imgsz,
        conf=args.conf,
        retina_masks=True,
        verbose=False,
    )

    vis_list: List[np.ndarray] = []
    summary_report: Dict[str, dict] = {}
    detected_cameras = 0

    print(f"\n{'카메라':<10} | {'해상도':<11} | {'탐지 수':<7} | {'평균 conf':<9} | {'최고 conf':<9} | 상세 결과")
    print("-" * 74)

    for cam_name, img, res in zip(ordered_names, ordered_imgs, results):
        vis, dets = draw_predictions(img, cam_name, res, class_names, force_label=args.force_label)
        cv2.imwrite(str(out_dir / f"{cam_name}_pred.jpg"), vis)
        vis_list.append(vis)

        confs = [d["confidence"] for d in dets]
        if dets:
            detected_cameras += 1
            mean_c = float(np.mean(confs))
            max_c = float(np.max(confs))
            detail = ", ".join(f"{d['class_name']}({d['confidence']:.2f})" for d in dets)
        else:
            mean_c, max_c = 0.0, 0.0
            detail = "미검출"

        h, w = img.shape[:2]
        print(f"{cam_name:<10} | {f'{w}x{h}':<11} | {len(dets):<7} | {mean_c:<9.3f} | {max_c:<9.3f} | {detail}")
        summary_report[cam_name] = {
            "resolution": [w, h],
            "num_detections": len(dets),
            "mean_confidence": round(mean_c, 4),
            "max_confidence": round(max_c, 4),
            "detections": dets,
        }

    target_w, target_h = 960, 540
    resized = [cv2.resize(v, (target_w, target_h)) for v in vis_list]
    top_row = np.hstack([resized[0], resized[1]])
    bot_row = np.hstack([resized[2], resized[3]])
    grid = np.vstack([top_row, bot_row])
    grid_path = out_dir / "CCTV_4SPLIT_GRID.jpg"
    cv2.imwrite(str(grid_path), grid)

    meta = {
        "tag": args.tag,
        "weights": str(args.weights),
        "model_classes": class_names,
        "imgsz": args.imgsz,
        "conf_threshold": args.conf,
        "detected_cameras_count": detected_cameras,
        "cameras": summary_report,
    }
    (out_dir / "summary.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")

    print("-" * 74)
    print(f"[요약] 총 4대 중 {detected_cameras}대 CCTV에서 오염물 검출됨 (태그: {args.tag})")
    print(f"[저장 완료] 4분할 통합 이미지: {grid_path}")
    print(f"[저장 폴더] 개별 이미지 및 JSON: {out_dir}\n")


if __name__ == "__main__":
    main()
