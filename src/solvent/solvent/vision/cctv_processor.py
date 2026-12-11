"""순수 OpenCV 기반 CCTV 프레임 합성 및 후처리 모듈 (ROS 비의존)."""

from typing import Dict, Tuple

import cv2
import numpy as np

CCTV_ORDER = ("NW", "NE", "SW", "SE")


def annotate_frame(frame: np.ndarray, label: str) -> np.ndarray:
    """개별 CCTV 프레임 좌상단에 카메라 라벨을 그립니다."""
    annotated = frame.copy()
    cv2.putText(
        annotated,
        f"CCTV_{label}",
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (0, 255, 0),
        2,
        cv2.LINE_AA,
    )
    return annotated


def compose_cctv_grid(
    frames: Dict[str, np.ndarray],
    tile_size: Tuple[int, int] = (640, 360),
) -> np.ndarray:
    """4개 CCTV(NW, NE, SW, SE) BGR 프레임을 2x2 그리드 이미지로 합성합니다."""
    width, height = tile_size
    tiles = {}

    for key in CCTV_ORDER:
        frame = frames.get(key)
        if frame is None or frame.size == 0:
            tile = np.zeros((height, width, 3), dtype=np.uint8)
        elif frame.shape[1] != width or frame.shape[0] != height:
            tile = cv2.resize(frame, (width, height))
        else:
            tile = frame
        tiles[key] = annotate_frame(tile, key)

    top_row = np.hstack([tiles["NW"], tiles["NE"]])
    bottom_row = np.hstack([tiles["SW"], tiles["SE"]])
    return np.vstack([top_row, bottom_row])
