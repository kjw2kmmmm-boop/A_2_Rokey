"""
YOLO11n-seg (또는 YOLOv8n-seg) ONNX 인스턴스 세그멘테이션 추론기 및 Lab 색 차이 안전망 모듈.

특징:
- PyTorch 설치 없이 시스템의 OpenCV `cv2.dnn` (1순위) 또는 `onnxruntime` (2순위)으로 동작한다.
- YOLO-seg ONNX의 두 출력 텐서(검출+마스크 계수, 160x160 프로토타입)를 순수 numpy로 디코딩한다.
- 로봇 마스킹(robot_ignore_mask)을 적용해 로봇 영역을 제외하고 가림 보류(occluded) 여부를 판정한다.
- 모델 학습 전이거나 고정 CCTV 병렬 안전망으로 쓰는 `LabColorFallbackSegmentor`를 함께 제공한다.
"""
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import numpy as np

NUM_MASK_PROTOS = 32


@dataclass
class YoloSegParams:
    """YOLO11n-seg ONNX 추론 및 바닥 면적 변환 설정값."""

    input_size_px: int = 640               # ONNX 모델 입력 해상도 (정사각형)
    conf_threshold: float = 0.35           # 최소 검출 신뢰도
    iou_threshold: float = 0.45            # NMS IoU 임계값
    mask_threshold: float = 0.50           # 시그모이드 마스크 이진화 기준
    target_class_id: int = 0               # 액체 누출 클래스 번호 (단일 클래스 0)
    meters_per_pixel: float = 0.005        # 픽셀당 바닥 길이 근사치 (m/px)
    occlusion_hold_ratio: float = 0.25     # ROI 대비 로봇 마스크 겹침 보류 비율


@dataclass
class SegmentationResult:
    """세그멘테이션 결과 (마스크, 픽셀 수, 바닥 면적 m², 최고 신뢰도, 가림 여부)."""

    mask: np.ndarray
    pixel_count: int
    area_m2: float
    max_confidence: float
    boxes_xyxy: List[Tuple[int, int, int, int]]
    occluded: bool


def _sigmoid(x: np.ndarray) -> np.ndarray:
    """수치 오버플로 방지 시그모이드를 계산한다."""
    clipped = np.clip(x, -40.0, 40.0)
    return 1.0 / (1.0 + np.exp(-clipped))


def decode_yolo_seg_outputs(
    det_output: np.ndarray,
    proto_output: np.ndarray,
    orig_hw: Tuple[int, int],
    params: Optional[YoloSegParams] = None,
) -> Tuple[np.ndarray, List[Tuple[int, int, int, int]], float]:
    """YOLO11-seg / YOLOv8-seg ONNX 출력 텐서를 원본 해상도 이진 마스크로 디코딩한다."""
    cfg = params or YoloSegParams()
    orig_h, orig_w = orig_hw
    combined_mask = np.zeros((orig_h, orig_w), dtype=np.uint8)

    preds = np.squeeze(det_output, axis=0)
    if preds.ndim != 2 or preds.shape[0] <= 4 + NUM_MASK_PROTOS:
        raise ValueError(f'예상치 못한 YOLO-seg 출력 크기입니다: {det_output.shape}')

    preds = preds.T
    num_classes = preds.shape[1] - 4 - NUM_MASK_PROTOS
    if cfg.target_class_id >= num_classes:
        raise ValueError(
            f'target_class_id={cfg.target_class_id} 가 클래스 수({num_classes})를 벗어났습니다.'
        )

    scores = preds[:, 4 + cfg.target_class_id]
    keep = scores >= cfg.conf_threshold
    if not np.any(keep):
        return combined_mask, [], 0.0

    filtered = preds[keep]
    scores = scores[keep]
    boxes_cxcywh = filtered[:, :4]
    mask_coeffs = filtered[:, 4 + num_classes:]

    x1 = boxes_cxcywh[:, 0] - boxes_cxcywh[:, 2] * 0.5
    y1 = boxes_cxcywh[:, 1] - boxes_cxcywh[:, 3] * 0.5
    nms_boxes = np.stack([x1, y1, boxes_cxcywh[:, 2], boxes_cxcywh[:, 3]], axis=1).tolist()
    indices = cv2.dnn.NMSBoxes(
        nms_boxes, scores.tolist(), cfg.conf_threshold, cfg.iou_threshold
    )
    if len(indices) == 0:
        return combined_mask, [], 0.0

    flat_idx = np.asarray(indices).flatten()
    protos = np.squeeze(proto_output, axis=0)
    _, proto_h, proto_w = protos.shape

    scale_x = orig_w / float(cfg.input_size_px)
    scale_y = orig_h / float(cfg.input_size_px)
    proto_scale_x = proto_w / float(cfg.input_size_px)
    proto_scale_y = proto_h / float(cfg.input_size_px)

    final_boxes: List[Tuple[int, int, int, int]] = []
    max_conf = float(np.max(scores[flat_idx]))

    selected_coeffs = mask_coeffs[flat_idx]
    raw_masks = _sigmoid(selected_coeffs @ protos.reshape(NUM_MASK_PROTOS, -1))
    raw_masks = raw_masks.reshape(-1, proto_h, proto_w)

    for k, idx in enumerate(flat_idx):
        cx, cy, bw, bh = boxes_cxcywh[idx]
        bx1 = max(0.0, cx - bw * 0.5)
        by1 = max(0.0, cy - bh * 0.5)
        bx2 = min(float(cfg.input_size_px), cx + bw * 0.5)
        by2 = min(float(cfg.input_size_px), cy + bh * 0.5)

        px1 = int(np.floor(bx1 * proto_scale_x))
        py1 = int(np.floor(by1 * proto_scale_y))
        px2 = int(np.ceil(bx2 * proto_scale_x))
        py2 = int(np.ceil(by2 * proto_scale_y))

        cropped_proto = np.zeros((proto_h, proto_w), dtype=np.float32)
        cropped_proto[py1:py2, px1:px2] = raw_masks[k, py1:py2, px1:px2]

        resized = cv2.resize(cropped_proto, (orig_w, orig_h), interpolation=cv2.INTER_LINEAR)
        inst_mask = (resized >= cfg.mask_threshold).astype(np.uint8) * 255
        combined_mask = cv2.bitwise_or(combined_mask, inst_mask)

        ox1 = max(0, int(round(bx1 * scale_x)))
        oy1 = max(0, int(round(by1 * scale_y)))
        ox2 = min(orig_w, int(round(bx2 * scale_x)))
        oy2 = min(orig_h, int(round(bx2 * scale_y)))
        final_boxes.append((ox1, oy1, ox2, oy2))

    return combined_mask, final_boxes, max_conf


class YoloOnnxSegmentor:
    """YOLO11n-seg ONNX 모델 추론기 (OpenCV DNN 우선, ONNX Runtime 폴백)."""

    def __init__(self, onnx_path: str, params: Optional[YoloSegParams] = None) -> None:
        """ONNX 파일 경로와 설정으로 추론 백엔드를 초기화한다."""
        self.onnx_path = Path(onnx_path)
        if not self.onnx_path.is_file():
            raise FileNotFoundError(f'ONNX 모델 파일을 찾을 수 없습니다: {self.onnx_path}')
        self.params = params or YoloSegParams()
        self.backend: str = ''
        self._cv_net = None
        self._ort_session = None
        self._ort_input_name = ''
        self._load_model()

    def _load_model(self) -> None:
        """추론 모델을 OpenCV DNN으로 먼저 로드하고 실패 시 ONNX Runtime으로 폴백한다."""
        try:
            net = cv2.dnn.readNetFromONNX(str(self.onnx_path))
            net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
            net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
            self._cv_net = net
            self.backend = 'opencv_dnn'
            return
        except cv2.error as cv_err:
            try:
                import onnxruntime as ort  # type: ignore
            except ImportError as exc:
                raise RuntimeError(
                    f'OpenCV DNN 로드 실패({cv_err}) 및 onnxruntime 미설치 상태입니다.'
                ) from exc
            self._ort_session = ort.InferenceSession(
                str(self.onnx_path), providers=['CPUExecutionProvider']
            )
            self._ort_input_name = self._ort_session.get_inputs()[0].name
            self.backend = 'onnxruntime'

    def predict(
        self,
        bgr_image: np.ndarray,
        watch_roi_mask: Optional[np.ndarray] = None,
        robot_ignore_mask: Optional[np.ndarray] = None,
    ) -> SegmentationResult:
        """BGR 이미지에서 액체 누출 마스크와 바닥 면적(m²)을 추론한다."""
        orig_h, orig_w = bgr_image.shape[:2]
        size = self.params.input_size_px
        blob = cv2.dnn.blobFromImage(
            bgr_image, 1.0 / 255.0, (size, size), (0, 0, 0), swapRB=True, crop=False
        )

        if self.backend == 'opencv_dnn' and self._cv_net is not None:
            self._cv_net.setInput(blob)
            out_names = self._cv_net.getUnconnectedOutLayersNames()
            outputs = self._cv_net.forward(out_names)
        elif self._ort_session is not None:
            outputs = self._ort_session.run(None, {self._ort_input_name: blob})
        else:
            raise RuntimeError('추론 백엔드가 초기화되지 않았습니다.')

        if outputs[0].ndim == 3:
            det_out, proto_out = outputs[0], outputs[1]
        else:
            proto_out, det_out = outputs[0], outputs[1]

        mask, boxes, max_conf = decode_yolo_seg_outputs(
            det_out, proto_out, (orig_h, orig_w), self.params
        )
        return _postprocess_area(
            mask, boxes, max_conf, self.params, watch_roi_mask, robot_ignore_mask
        )


class LabColorFallbackSegmentor:
    """고정 기준 화면과의 Lab 색 차이로 누출 마스크를 뽑는 경량 추출기."""

    def __init__(
        self,
        color_diff_threshold: float = 15.0,
        min_component_px: int = 30,
        params: Optional[YoloSegParams] = None,
    ) -> None:
        """색 차이 기준과 최소 픽셀 크기로 추출기를 초기화한다."""
        self.color_diff_threshold = color_diff_threshold
        self.min_component_px = min_component_px
        self.params = params or YoloSegParams()
        self._ref_lab: Optional[np.ndarray] = None

    def set_reference(self, bgr_image: np.ndarray) -> None:
        """누출이 없는 깨끗한 초기 배경 이미지를 고정 기준으로 등록한다."""
        blurred = cv2.GaussianBlur(bgr_image, (5, 5), 0)
        self._ref_lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2Lab).astype(np.float32)

    def predict(
        self,
        bgr_image: np.ndarray,
        watch_roi_mask: Optional[np.ndarray] = None,
        robot_ignore_mask: Optional[np.ndarray] = None,
    ) -> SegmentationResult:
        """고정 기준 화면 대비 Lab 유클리드 색 차이로 변화 영역 마스크와 면적을 계산한다."""
        if self._ref_lab is None:
            self.set_reference(bgr_image)
            empty = np.zeros(bgr_image.shape[:2], dtype=np.uint8)
            return SegmentationResult(empty, 0, 0.0, 0.0, [], False)

        blurred = cv2.GaussianBlur(bgr_image, (5, 5), 0)
        cur_lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2Lab).astype(np.float32)
        diff = np.linalg.norm(cur_lab - self._ref_lab, axis=2)

        raw_mask = (diff >= self.color_diff_threshold).astype(np.uint8) * 255
        raw_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(raw_mask)
        clean_mask = np.zeros_like(raw_mask)
        boxes: List[Tuple[int, int, int, int]] = []
        for idx in range(1, num_labels):
            area_px = int(stats[idx, cv2.CC_STAT_AREA])
            if area_px >= self.min_component_px:
                clean_mask[labels == idx] = 255
                x = int(stats[idx, cv2.CC_STAT_LEFT])
                y = int(stats[idx, cv2.CC_STAT_TOP])
                w = int(stats[idx, cv2.CC_STAT_WIDTH])
                h = int(stats[idx, cv2.CC_STAT_HEIGHT])
                boxes.append((x, y, x + w, y + h))

        conf = 1.0 if boxes else 0.0
        return _postprocess_area(
            clean_mask, boxes, conf, self.params, watch_roi_mask, robot_ignore_mask
        )


def _postprocess_area(
    mask: np.ndarray,
    boxes: List[Tuple[int, int, int, int]],
    max_conf: float,
    params: YoloSegParams,
    watch_roi_mask: Optional[np.ndarray],
    robot_ignore_mask: Optional[np.ndarray],
) -> SegmentationResult:
    """감시 영역(ROI) 필터링, 로봇 마스킹 제외 및 가림(occluded) 여부를 판정한다."""
    effective_mask = mask.copy()
    occluded = False

    if watch_roi_mask is not None:
        effective_mask = cv2.bitwise_and(effective_mask, watch_roi_mask)

    if robot_ignore_mask is not None:
        roi_area = (
            int(np.count_nonzero(watch_roi_mask))
            if watch_roi_mask is not None
            else mask.shape[0] * mask.shape[1]
        )
        overlap_px = int(
            np.count_nonzero(
                cv2.bitwise_and(robot_ignore_mask, watch_roi_mask)
                if watch_roi_mask is not None
                else robot_ignore_mask
            )
        )
        if roi_area > 0 and (overlap_px / float(roi_area)) >= params.occlusion_hold_ratio:
            occluded = True
        effective_mask = cv2.bitwise_and(effective_mask, cv2.bitwise_not(robot_ignore_mask))

    pixel_count = int(np.count_nonzero(effective_mask))
    area_m2 = pixel_count * (params.meters_per_pixel ** 2)
    return SegmentationResult(
        mask=effective_mask,
        pixel_count=pixel_count,
        area_m2=area_m2,
        max_confidence=max_conf,
        boxes_xyxy=boxes,
        occluded=occluded,
    )
