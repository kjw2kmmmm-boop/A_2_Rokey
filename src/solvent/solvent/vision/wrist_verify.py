"""
손목 RGB-D 한 장으로 '이 구역에 누출이 있나?' 를 있음/없음/모름으로 판정한다 (ROS 없음).

넓이·가림 계산은 post_clean_check.measure_post_clean 을 쓰고, 여기서는 판정 규칙만 정한다.
  - 누출이 보이면 일부가 가려져 있어도 REMAIN (있는 것은 확실하다)
  - 누출이 안 보여도 구역을 충분히 못 봤으면 UNKNOWN (가려진 곳에 남았을 수 있다)
  - 구역을 충분히 봤고 누출이 없을 때만 CLEAN
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

from .floor_leak_check import FloorLeakParams
from .post_clean_check import measure_post_clean
from .spill_tracker import AreaVerdict, Box


@dataclass(frozen=True)
class VerifyOptions:
    """판정 기준 (config/wrist_inspector.yaml)."""

    max_residual_m2: float = 0.002    # 이보다 작은 얼룩은 잡음으로 본다
    min_coverage: float = 0.98        # 요청 구역을 이 비율 이상 봐야 CLEAN
    search_margin_m: float = 0.2      # 요청 구역 바깥 이만큼까지 누출을 찾는다 (확인하러 오는 동안 퍼짐)
    floor_z_m: float = 0.0

    def __post_init__(self) -> None:
        """범위를 벗어나면 ValueError."""
        if not (math.isfinite(self.max_residual_m2) and self.max_residual_m2 >= 0):
            raise ValueError('max_residual_m2 는 0 이상이어야 합니다')
        if not 0 < self.min_coverage <= 1:
            raise ValueError('min_coverage 는 0 초과 1 이하여야 합니다')
        if not (math.isfinite(self.search_margin_m) and self.search_margin_m >= 0):
            raise ValueError('search_margin_m 는 0 이상이어야 합니다')
        if not math.isfinite(self.floor_z_m):
            raise ValueError('floor_z_m 는 유한한 값이어야 합니다')


@dataclass(frozen=True)
class VerifyResult:
    """판정 결과. 넓이 m², 좌표는 요청 구역과 같은 프레임(m)."""

    verdict: AreaVerdict
    residual_area_m2: float
    coverage: float
    remaining: tuple[Box, ...]
    circles: tuple = ()
    grid: tuple = ()


def verify_area(rgb: np.ndarray, depth_m: np.ndarray, intrinsics: np.ndarray,
                camera_to_frame: np.ndarray, regions: Sequence[Box],
                options: Optional[VerifyOptions] = None,
                detector: Optional[FloorLeakParams] = None) -> VerifyResult:
    """
    요청 구역(regions, m)에 누출이 있는지 판정한다.

    rgb: uint8 H x W x 3, depth_m: 광학 z 깊이(m), camera_to_frame: 광학 프레임 → regions 프레임 4x4.
    입력이 잘못되면 ValueError.
    """
    options = options or VerifyOptions()
    regions = tuple(regions)

    def measure(boxes: tuple):
        return measure_post_clean(rgb, depth_m, intrinsics, camera_to_frame, boxes,
                                  max_residual_m2=options.max_residual_m2,
                                  floor_z_m=options.floor_z_m, detector=detector)

    coverage = measure(regions).coverage
    wide = measure(tuple(box.inflated(options.search_margin_m) for box in regions))
    if wide.residual_area_m2 > options.max_residual_m2:
        return VerifyResult(AreaVerdict.REMAIN, wide.residual_area_m2, coverage, wide.remaining,
                            wide.circles, wide.grid)
    verdict = AreaVerdict.CLEAN if coverage >= options.min_coverage else AreaVerdict.UNKNOWN
    return VerifyResult(verdict, wide.residual_area_m2, coverage, (), (), wide.grid)
