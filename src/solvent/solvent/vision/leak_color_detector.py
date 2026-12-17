"""
흰색 탱크 주변에 새로 생긴 다른 색을 누출 후보로 찾는 CV 로직 (딥러닝 없음, ROS 없음).

탱크(IBC)는 흰색이고 색이 변하지 않는다는 점을 이용한다.

- 고정 카메라(CCTV, mode='static'):
  처음 몇 장으로 배경을 배운 뒤, 탱크 주변 띠(ring) 안에서 배경과 색이 크게 달라진 곳을 찾는다.
  카메라 위치·화각과 탱크 자리를 알면 set_watch_area() 로 '탱크 자리 둘레 바닥'을 정확히 준다
  (바닥이 연한 회색이라 흰색만으로는 탱크와 바닥이 잘 안 갈리기 때문).
  같은 자리에 confirm_sec 이상 남아 있으면 누출로 확정한다. 지나가는 로봇은 자리가 바뀌므로 확정되지 않는다.
- 움직이는 카메라(로봇 카메라, mode='moving'):
  배경을 배울 수 없으므로, 탱크 주변에서 채도가 높은 색(바닥 회색·탱크 흰색·바닥선 노랑이 아닌 색)을 찾고
  confirm_sec 동안 연속으로 보이면 확정한다.

이미지는 BGR(uint8, OpenCV 기본)이다. 반환하는 좌표는 이미지 크기에 대한 비율(0~1)이다.
"""
from dataclasses import dataclass, field, replace
import math
from typing import Optional
import warnings

import cv2
import numpy as np
from solvent.common.geometry import quaternion_wxyz_to_matrix

STATE_WARMING = 'warming'      # 배경 학습 중 (고정 카메라)
STATE_OK = 'ok'                # 이상 없음
STATE_CANDIDATE = 'candidate'  # 다른 색이 보이지만 아직 확정 전
STATE_LEAK = 'leak'            # 누출 확정


@dataclass
class LeakDetectorParams:
    """감지 파라미터. 기본값은 640 px 폭 기준이다 (config/leak_detector.yaml 에서 바꾼다)."""

    mode: str = 'static'                 # 'static' (CCTV) | 'moving' (로봇 카메라)
    working_width_px: int = 640          # 이 폭으로 줄여서 처리한다
    tank_saturation_max: int = 45        # 흰색 탱크: 채도 이하 (HSV, 0~255)
    tank_value_min: int = 165            # 흰색 탱크: 밝기 이상 (HSV, 0~255)
    # 흰색 탱크: 화면 밝기 중앙값(대부분 바닥)보다 이만큼 더 밝아야 한다. 바닥이 연한 회색이라서 필요
    tank_value_margin: int = 30
    tank_min_area_px: int = 600          # 이보다 작은 흰 덩어리는 탱크로 보지 않는다
    ring_px: int = 45                    # 탱크 둘레 몇 px 까지를 '주변'으로 볼지
    color_diff_threshold: float = 28.0   # static: 배경과의 Lab 색 차이 기준
    saturation_min: int = 80             # moving: 이 채도 이상이면 '다른 색'
    # 무시할 색상 구간 (H, 0~180). 기본: 바닥선 노랑
    exclude_hue_ranges: list = field(default_factory=lambda: [[15, 35]])
    # 위 색상이라도 이보다 밝을 때만 무시한다 (밝은 노란 바닥선은 무시, 같은 색조의 어두운 갈색 액체는 잡음)
    exclude_value_min: int = 150
    min_region_px: int = 120             # 이보다 작은 후보는 잡음으로 버린다
    confirm_sec: float = 3.0             # 이 시간 이상 같은 자리에 있으면 누출 확정
    forget_sec: float = 2.0              # 후보가 이 시간 동안 안 보이면 지운다 (확정된 것은 유지)
    # 확정된 누출이 이 시간 동안 계속 안 보이면 지운다. 0 = reset() 전까지 유지 (가려져도 경보 유지, 기본)
    confirmed_clear_sec: float = 0.0
    max_shift_ratio: float = 0.05        # 같은 후보로 볼 중심 이동 한계 (이미지 폭 대비)
    warmup_frames: int = 6               # static: 배경 학습에 쓸 프레임 수
    background_learning_rate: float = 0.02  # static: 이상 없는 곳의 배경을 천천히 따라간다 (조명 변화 대응)
    blur_kernel_px: int = 5              # 전처리 가우시안 블러 커널 크기 (0 = 끔, 홀수)

    def validate(self) -> None:
        """범위를 벗어난 값이면 ValueError."""
        if self.mode not in ('static', 'moving'):
            raise ValueError(f"mode 는 'static' 또는 'moving' 이어야 합니다: {self.mode}")
        if self.working_width_px < 160:
            raise ValueError('working_width_px 는 160 이상이어야 합니다')
        if self.confirm_sec <= 0 or self.forget_sec <= 0:
            raise ValueError('confirm_sec, forget_sec 는 0보다 커야 합니다')
        if self.confirmed_clear_sec < 0:
            raise ValueError('confirmed_clear_sec 는 0 이상이어야 합니다 (0 = 계속 유지)')
        if not 0.0 <= self.background_learning_rate <= 1.0:
            raise ValueError('background_learning_rate 는 0~1 이어야 합니다')
        if self.warmup_frames < 1:
            raise ValueError('warmup_frames 는 1 이상이어야 합니다')
        if self.blur_kernel_px < 0 or (self.blur_kernel_px > 0 and self.blur_kernel_px % 2 == 0):
            raise ValueError('blur_kernel_px 는 0 또는 양의 홀수여야 합니다')


@dataclass
class Region:
    """누출 후보 하나. bbox·contour 는 이미지 크기 대비 비율."""

    region_id: int
    bbox: tuple                 # (x, y, w, h)
    contour: list               # [(x, y), ...] 단순화한 외곽선
    area_ratio: float           # 이미지 면적 대비
    first_seen_sec: float       # 처음 보인 시각 (입력 시각 기준)
    last_seen_sec: float
    confirmed: bool = False
    anchor: tuple = (0.0, 0.0)  # 처음 보인 자리 (중심, 비율). 여기서 멀어지면 '움직이는 물체'로 보고 시간을 다시 잰다
    last_occluded_sec: float = float('-inf')  # 로봇 마스크(ignore)에 가려져 만료를 보류한 마지막 시각

    def center(self) -> tuple:
        """박스 중심 (비율)."""
        return (self.bbox[0] + self.bbox[2] / 2, self.bbox[1] + self.bbox[3] / 2)

    def floor_center(self) -> tuple:
        """
        바닥 위치 추정에 쓸 화면 점 (비율): 외곽선의 무게중심.

        액체는 바닥에 납작하게 깔리므로 박스 아래쪽이 아니라 영역 가운데를 쓴다.
        """
        if len(self.contour) >= 3:
            pts = np.array(self.contour, dtype=np.float32)
            m = cv2.moments(pts)
            if m['m00'] > 1e-9:
                return (m['m10'] / m['m00'], m['m01'] / m['m00'])
        return self.center()

    def to_dict(self) -> dict:
        """JSON 으로 보낼 형태."""
        return {
            'id': self.region_id,
            'bbox': [round(v, 4) for v in self.bbox],
            'contour': [[round(x, 4), round(y, 4)] for x, y in self.contour],
            'area_ratio': round(self.area_ratio, 5),
            'first_seen': self.first_seen_sec,
            'state': STATE_LEAK if self.confirmed else STATE_CANDIDATE,
        }


def white_tank_mask(hsv: np.ndarray, params: LeakDetectorParams) -> np.ndarray:
    """흰색 탱크 영역 (uint8 0/255). 작은 흰 점(조명 반사 등)은 뺀다."""
    s, v = hsv[..., 1], hsv[..., 2]
    # 조명이 바뀌어도 '바닥보다 확실히 밝은 흰색'만 탱크로 본다
    threshold = max(params.tank_value_min, int(np.median(v)) + params.tank_value_margin)
    white = (s <= params.tank_saturation_max) & (v >= threshold)
    mask = white.astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    keep = np.zeros_like(mask)
    for i in range(1, count):
        if stats[i, cv2.CC_STAT_AREA] >= params.tank_min_area_px:
            keep[labels == i] = 255
    return keep


def ring_around(mask: np.ndarray, ring_px: int) -> np.ndarray:
    """Mask 둘레 ring_px 폭의 띠 (mask 자체는 제외)."""
    if ring_px <= 0 or not mask.any():
        return np.zeros_like(mask)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * ring_px + 1, 2 * ring_px + 1))
    return cv2.dilate(mask, k) & ~mask


def hue_excluded(hsv: np.ndarray, ranges: list, value_min: int = 0) -> np.ndarray:
    """exclude_hue_ranges 에 들고 value_min 이상 밝은 픽셀 (bool)."""
    h = hsv[..., 0]
    out = np.zeros(h.shape, dtype=bool)
    for lo, hi in ranges:
        out |= (h >= lo) & (h <= hi)
    return out & (hsv[..., 2] >= value_min)


def components(mask: np.ndarray, min_px: int) -> list:
    """(bbox_px, contour_px, area_px) 목록. bbox_px = (x, y, w, h)."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    out = []
    for i in range(1, count):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_px:
            continue
        keys = (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT)
        x, y, w, h = (int(stats[i, k]) for k in keys)
        found = cv2.findContours(
            (labels == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        contour = []
        if found:
            biggest = max(found, key=cv2.contourArea)
            approx = cv2.approxPolyDP(biggest, 2.0, True)
            contour = [(int(p[0][0]), int(p[0][1])) for p in approx]
        out.append(((x, y, w, h), contour, area))
    return out


class LeakColorDetector:
    """카메라 하나의 누출 감지 상태를 들고 있는다. 프레임마다 update() 를 부른다."""

    def __init__(self, params: LeakDetectorParams) -> None:
        params.validate()
        self.params = params
        self._background: Optional[np.ndarray] = None   # Lab float32
        self._background_valid: Optional[np.ndarray] = None  # 배경을 실제로 본 픽셀 (로봇에 가려진 곳 제외)
        self._warmup: list = []
        self._tank_mask: Optional[np.ndarray] = None
        self._regions: list = []
        self._next_id = 1
        self._size: Optional[tuple] = None
        self._watch_area: Optional[np.ndarray] = None   # 원본 크기 uint8, set_watch_area() 로 준다

    def set_watch_area(self, mask: Optional[np.ndarray]) -> None:
        """고정 카메라에서 볼 곳 (원본 크기 uint8). None 이면 흰색 탱크 둘레를 쓴다."""
        self._watch_area = mask

    def reset(self) -> None:
        """배경과 후보를 모두 지운다 (카메라 위치가 바뀌었거나 누출 처리가 끝났을 때)."""
        watch = self._watch_area
        self.__init__(self.params)
        self._watch_area = watch

    @property
    def regions(self) -> list:
        """현재 후보·확정 목록."""
        return list(self._regions)

    def update(self, bgr: np.ndarray, time_sec: float,
               ignore_mask: Optional[np.ndarray] = None,
               forget_mask: Optional[np.ndarray] = None) -> tuple:
        """
        프레임 하나를 처리한다. (state, regions) 반환.

        time_sec: 영상 시각(초). ignore_mask: 원본 크기 uint8, 0 이 아닌 곳은 보지 않는다
        (로봇이 있는 자리 등). 배경도 그곳은 갱신하지 않는다.
        forget_mask: 원본 크기 uint8, 0 이 아닌 곳은 배경을 잊고 다시 보일 때 새로 배운다.
        지게차가 탱크를 들고 내리는 칸처럼 모습이 바뀌는 곳에만 쓴다 (그 순간 생긴 누출도 배경이 된다).
        """
        small = self._resize(bgr)
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        ignore = None
        if ignore_mask is not None:
            ignore = cv2.resize(ignore_mask, self._size, interpolation=cv2.INTER_NEAREST) > 0
        if forget_mask is not None and self._background_valid is not None:
            forget = cv2.resize(forget_mask, self._size, interpolation=cv2.INTER_NEAREST) > 0
            self._background_valid &= ~forget
        if self.params.mode == 'static':
            found = self._static_candidates(small, hsv, ignore)
            if found is None:
                return STATE_WARMING, []
        else:
            found = self._moving_candidates(hsv, ignore)
        self._track(found, time_sec, ignore)
        if any(r.confirmed for r in self._regions):
            return STATE_LEAK, self.regions
        if self._regions:
            return STATE_CANDIDATE, self.regions
        return STATE_OK, []

    # ── 내부 ────────────────────────────────────────────────
    def _resize(self, bgr: np.ndarray) -> np.ndarray:
        h, w = bgr.shape[:2]
        scale = self.params.working_width_px / w
        size = (self.params.working_width_px, max(1, round(h * scale)))
        if self._size is not None and self._size != size:
            self.reset()   # 해상도가 바뀌면 배경을 다시 배운다
        self._size = size
        if scale < 1:
            small = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        elif scale > 1:
            small = cv2.resize(bgr, size, interpolation=cv2.INTER_LINEAR)
        else:
            small = bgr
        k = self.params.blur_kernel_px
        return cv2.GaussianBlur(small, (k, k), 0) if k >= 3 else small

    def _static_candidates(self, small: np.ndarray, hsv: np.ndarray,
                           ignore: Optional[np.ndarray]) -> Optional[list]:
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB).astype(np.float32)
        visible = np.ones(lab.shape[:2], bool) if ignore is None else ~ignore
        if self._background is None:
            sample = lab.copy()
            sample[~visible] = np.nan   # 로봇에 가려진 곳은 배경으로 배우지 않는다 (유령 방지)
            self._warmup.append(sample)
            if len(self._warmup) < self.params.warmup_frames:
                return None
            stack = np.stack(self._warmup)
            self._background_valid = ~np.isnan(stack[..., 0]).all(axis=0)
            with np.errstate(all='ignore'), warnings.catch_warnings():
                warnings.simplefilter('ignore', RuntimeWarning)   # 한 번도 안 보인 픽셀 (아래에서 처리)
                # 중앙값: 배경 학습 중 잠깐 지나간 것의 영향이 적다
                self._background = np.nan_to_num(np.nanmedian(stack, axis=0)).astype(np.float32)
            self._warmup = []
            bg_bgr = cv2.cvtColor(self._background.astype(np.uint8), cv2.COLOR_LAB2BGR)
            self._tank_mask = white_tank_mask(cv2.cvtColor(bg_bgr, cv2.COLOR_BGR2HSV), self.params)
        if self._watch_area is not None:
            roi = cv2.resize(self._watch_area, self._size, interpolation=cv2.INTER_NEAREST) > 0
        else:
            roi = ring_around(self._tank_mask, self.params.ring_px) > 0
        # 학습 때 가려져서 배경을 모르던 곳은, 처음 보이는 순간의 모습을 배경으로 삼는다
        new = visible & ~self._background_valid
        if new.any():
            self._background[new] = lab[new]
            self._background_valid |= new
        diff = np.linalg.norm(lab - self._background, axis=2)
        changed = (diff > self.params.color_diff_threshold) & self._background_valid & ~new
        now_white = white_tank_mask(hsv, self.params) > 0
        excluded = hue_excluded(hsv, self.params.exclude_hue_ranges,
                                self.params.exclude_value_min)
        keep = changed & roi & ~now_white & ~excluded
        if ignore is not None:
            keep &= ~ignore
        mask = cv2.morphologyEx(keep.astype(np.uint8) * 255, cv2.MORPH_OPEN,
                                np.ones((3, 3), np.uint8))
        # 탱크 모서리·바닥선에 잘려 조각난 같은 웅덩이를 하나로 붙인다
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        # 배경은 바뀌지 않은 곳만 천천히 갱신한다 (누출·로봇이 배경에 묻히지 않게)
        still = ~(cv2.dilate(mask, np.ones((9, 9), np.uint8)) > 0)
        if ignore is not None:
            still &= ~ignore
        a = self.params.background_learning_rate
        self._background[still] = (1 - a) * self._background[still] + a * lab[still]
        return components(mask, self.params.min_region_px)

    def _moving_candidates(self, hsv: np.ndarray, ignore: Optional[np.ndarray]) -> list:
        tanks = white_tank_mask(hsv, self.params)
        roi = ring_around(tanks, self.params.ring_px) > 0
        colorful = hsv[..., 1] >= self.params.saturation_min
        excluded = hue_excluded(hsv, self.params.exclude_hue_ranges,
                                self.params.exclude_value_min)
        keep = colorful & roi & ~excluded
        if ignore is not None:
            keep &= ~ignore
        mask = cv2.morphologyEx(keep.astype(np.uint8) * 255, cv2.MORPH_OPEN,
                                np.ones((3, 3), np.uint8))
        return components(mask, self.params.min_region_px)

    @staticmethod
    def _occluded_by_mask(region: Region, ignore: np.ndarray) -> bool:
        """Region 이 로봇 마스킹(ignore)에 가려져 안 보이는 상태인지 판정한다."""
        h, w = ignore.shape[:2]
        cx, cy = region.center()
        ix = min(max(int(cx * w), 0), w - 1)
        iy = min(max(int(cy * h), 0), h - 1)
        if ignore[iy, ix]:
            return True
        x, y, bw, bh = region.bbox
        x0, x1 = max(int(x * w), 0), min(int(math.ceil((x + bw) * w)), w)
        y0, y1 = max(int(y * h), 0), min(int(math.ceil((y + bh) * h)), h)
        if x1 <= x0 or y1 <= y0:
            return False
        return float(ignore[y0:y1, x0:x1].mean()) >= 0.5

    def _track(self, found: list, time_sec: float,
               ignore: Optional[np.ndarray] = None) -> None:
        w, h = self._size
        max_shift = self.params.max_shift_ratio
        # 움직이는 카메라는 화면 속 위치가 계속 바뀌므로 '연속으로 보였는지'만 본다
        moving = self.params.mode == 'moving'
        unmatched = list(self._regions)
        for (x, y, bw, bh), contour, area in found:
            bbox = (x / w, y / h, bw / w, bh / h)
            center = (bbox[0] + bbox[2] / 2, bbox[1] + bbox[3] / 2)
            match = None
            for r in unmatched:
                cx, cy = r.center()
                if moving or math.hypot(cx - center[0], cy - center[1]) <= max_shift:
                    match = r
                    break
            pts = [(px / w, py / h) for px, py in contour]
            if match is None:
                match = Region(self._next_id, bbox, pts, area / (w * h), time_sec, time_sec,
                               anchor=center)
                self._next_id += 1
                self._regions.append(match)
            else:
                unmatched.remove(match)
                match.bbox, match.contour = bbox, pts
                match.area_ratio, match.last_seen_sec = area / (w * h), time_sec
                drift = math.hypot(center[0] - match.anchor[0], center[1] - match.anchor[1])
                if not moving and not match.confirmed and drift > max_shift:
                    # 처음 자리에서 벗어났다 = 지나가는 로봇 등. 지금 자리에서 다시 잰다
                    match.anchor, match.first_seen_sec = center, time_sec
            if time_sec - match.first_seen_sec >= self.params.confirm_sec:
                match.confirmed = True
        if ignore is not None:
            for r in unmatched:
                if self._occluded_by_mask(r, ignore):
                    # 로봇에 가려진 프레임은 만료 타이머를 진행하지 않는다 (last_seen_sec 는 유지)
                    r.last_occluded_sec = time_sec
        # 안 보이는 후보는 지운다. 확정된 누출은 confirmed_clear_sec 가 0 이면 reset() 전까지 유지
        # (가려져도 경보가 꺼지지 않게), 0 보다 크면 그 시간 동안 계속 안 보일 때 지운다
        clear = self.params.confirmed_clear_sec
        keep_confirmed_sec = clear if clear > 0 else float('inf')
        self._regions = [
            r for r in self._regions
            if time_sec - max(r.last_seen_sec, r.last_occluded_sec)
            <= (keep_confirmed_sec if r.confirmed else self.params.forget_sec)]


def project_points(points_m: np.ndarray, width_px: int, height_px: int,
                   position_m: tuple, orientation_wxyz: tuple,
                   focal_length_mm: float, horizontal_aperture_mm: float) -> np.ndarray:
    """
    월드 점(N×3, m)을 화면 픽셀(N×2)로. 카메라 뒤쪽 점은 NaN.

    카메라 규약은 floor_point_from_pixel 과 같다 (USD: -Z 를 보고 +Y 가 위).
    """
    fx = width_px * focal_length_mm / horizontal_aperture_mm
    rel = np.asarray(points_m, dtype=float) - np.asarray(position_m, dtype=float)
    cam = rel @ quaternion_wxyz_to_matrix(orientation_wxyz)   # 월드 → 카메라 (회전 행렬의 전치)
    depth = -cam[:, 2]
    out = np.full((len(cam), 2), np.nan)
    front = depth > 1e-3
    out[front, 0] = width_px / 2 + fx * cam[front, 0] / depth[front]
    out[front, 1] = height_px / 2 - fx * cam[front, 1] / depth[front]
    return out


def robot_ignore_mask(width_px: int, height_px: int, robots: list, calibration: dict,
                      margin_px: int = 12) -> np.ndarray:
    """
    로봇 자리를 화면에 칠한 마스크 (uint8 0/255).

    robots: [(x_m, y_m, radius_m, height_m), ...] map 프레임. 로봇을 원기둥 대신
    상자(2r × 2r × h)로 보고 꼭짓점 8개를 투영해 볼록 껍질을 칠한다.
    """
    mask = np.zeros((height_px, width_px), np.uint8)
    for x, y, r, h in robots:
        corners = np.array([[x + dx, y + dy, z]
                            for dx in (-r, r) for dy in (-r, r) for z in (0.0, h)])
        px = project_points(corners, width_px, height_px, **calibration)
        px = px[~np.isnan(px).any(axis=1)]
        if len(px) < 3:
            continue
        hull = cv2.convexHull(np.clip(px, -10 * width_px, 10 * width_px).astype(np.int32))
        cv2.fillConvexPoly(mask, hull, 255)
    if margin_px > 0 and mask.any():
        mask = cv2.dilate(mask, np.ones((2 * margin_px + 1, 2 * margin_px + 1), np.uint8))
    return mask


def tank_area_mask(width_px: int, height_px: int, areas: list, calibration: dict,
                   ring_m: float, tank_height_m: float) -> np.ndarray:
    """
    탱크 자리 둘레 바닥을 화면에 칠한 마스크 (uint8 0/255).

    areas: [(center_x_m, center_y_m, size_x_m, size_y_m), ...] map 프레임 탱크 자리.
    자리를 ring_m 만큼 넓힌 바닥 사각형을 칠하고, 탱크 몸통(높이 tank_height_m 상자)은 뺀다.
    """
    mask = np.zeros((height_px, width_px), np.uint8)
    body = np.zeros_like(mask)
    for cx, cy, sx, sy in areas:
        hx, hy = sx / 2 + ring_m, sy / 2 + ring_m
        _fill_projected(mask, [[cx + dx, cy + dy, 0.0] for dx in (-hx, hx) for dy in (-hy, hy)],
                        255, calibration)
        _fill_projected(body, _box_corners(cx, cy, sx, sy, tank_height_m), 255, calibration)
    return cv2.bitwise_and(mask, cv2.bitwise_not(body))


def _box_corners(cx: float, cy: float, sx: float, sy: float, height_m: float,
                 bottom_m: float = 0.0) -> list:
    """높이 bottom_m ~ height_m 에 있는 상자의 꼭짓점 8개 (map 프레임 m)."""
    return [[cx + dx, cy + dy, z] for dx in (-sx / 2, sx / 2) for dy in (-sy / 2, sy / 2)
            for z in (bottom_m, height_m)]


def _fill_projected(target: np.ndarray, corners: list, value: int, calibration: dict) -> None:
    """3D 점들을 화면에 투영해 볼록 껍질을 value 로 칠한다 (카메라 뒤의 점은 뺀다)."""
    height_px, width_px = target.shape[:2]
    px = project_points(np.array(corners), width_px, height_px, **calibration)
    px = px[~np.isnan(px).any(axis=1)]
    if len(px) >= 3:
        limit = 10 * width_px
        hull = cv2.convexHull(np.clip(px, -limit, limit).astype(np.int32))
        cv2.fillConvexPoly(target, hull, int(value))


def tank_surface_labels(width_px: int, height_px: int, areas: list, calibration: dict,
                        tank_height_m: float, bottom_m: float = 0.0) -> np.ndarray:
    """
    화면에서 탱크 몸통(벽·배출구)이 차지하는 곳에 탱크 번호를 칠한 라벨 이미지.

    areas: tank_area_mask 와 같은 형식이지만 (cx, cy, sx, sy) 는 속이 안 비치는 몸통(내부 용기) 크기를
    쓴다. 격자 철망까지 넣으면 철망 사이로 보이는 뒤쪽 바닥이 '탱크 표면'으로 잡힌다.
    bottom_m ~ tank_height_m: 몸통의 높이 범위 (m, 팔레트 위부터).
    반환: uint16, 0 = 탱크 아님, k = areas[k-1].
    탱크끼리 겹쳐 보이면 카메라에 가까운 탱크가 앞에 오도록 먼 것부터 칠한다.
    """
    labels = np.zeros((height_px, width_px), np.uint16)
    cam_x, cam_y = calibration['position_m'][0], calibration['position_m'][1]
    order = sorted(range(len(areas)),
                   key=lambda i: -math.hypot(areas[i][0] - cam_x, areas[i][1] - cam_y))
    for i in order:
        cx, cy, sx, sy = areas[i]
        _fill_projected(labels, _box_corners(cx, cy, sx, sy, tank_height_m, bottom_m), i + 1,
                        calibration)
    return labels


def mask_bounding_box(mask: np.ndarray, pad_px: int = 0) -> Optional[tuple]:
    """0 이 아닌 곳을 감싸는 사각형 (x0, y0, x1, y1), 이미지 안으로 자른다. 없으면 None."""
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    h, w = mask.shape[:2]
    return (max(int(xs.min()) - pad_px, 0), max(int(ys.min()) - pad_px, 0),
            min(int(xs.max()) + 1 + pad_px, w), min(int(ys.max()) + 1 + pad_px, h))


def region_in_frame(region: Region, box: tuple, width_px: int, height_px: int) -> Region:
    """
    잘라낸 영역(box = x0, y0, x1, y1 px) 기준 Region 을 전체 화면 비율 좌표로 바꾼 사본.

    region_id·시각·확정 여부는 그대로 둔다.
    """
    x0, y0, x1, y1 = box
    cw, ch = x1 - x0, y1 - y0

    def point(x: float, y: float) -> tuple:
        return ((x0 + x * cw) / width_px, (y0 + y * ch) / height_px)
    bx, by = point(region.bbox[0], region.bbox[1])
    return replace(
        region,
        bbox=(bx, by, region.bbox[2] * cw / width_px, region.bbox[3] * ch / height_px),
        contour=[point(x, y) for x, y in region.contour],
        area_ratio=region.area_ratio * cw * ch / (width_px * height_px),
        anchor=point(*region.anchor))


def floor_point_from_pixel(u_ratio: float, v_ratio: float, width_px: int, height_px: int,
                           position_m: tuple, orientation_wxyz: tuple,
                           focal_length_mm: float,
                           horizontal_aperture_mm: float) -> Optional[tuple]:
    """
    화면 점(비율)이 가리키는 바닥(z=0) 위치 (map 프레임 m). 바닥을 안 보면 None.

    카메라 자세는 Isaac Sim(USD) 카메라 규약: 카메라는 자기 -Z 방향을 보고 +Y 가 위.
    position_m, orientation_wxyz 는 카메라 prim 의 월드 위치·회전(쿼터니언 w,x,y,z).
    """
    fx = width_px * focal_length_mm / horizontal_aperture_mm
    x_cam = (u_ratio * width_px - width_px / 2) / fx
    y_cam = -(v_ratio * height_px - height_px / 2) / fx
    ray = quaternion_wxyz_to_matrix(orientation_wxyz) @ np.array([x_cam, y_cam, -1.0])
    origin = np.array(position_m, dtype=float)
    if ray[2] >= -1e-6:
        return None
    t = -origin[2] / ray[2]
    p = origin + t * ray
    return (float(p[0]), float(p[1]))


def floor_bounds_from_contour(contour: list, width_px: int, height_px: int,
                              calibration: dict) -> Optional[tuple]:
    """
    화면 외곽선(비율 점 목록)을 바닥에 내려 감싸는 사각형 (x_min, y_min, x_max, y_max) map m.

    점이 3개보다 적거나 하나라도 바닥을 안 보면 None (일부만으로 범위를 작게 말하지 않는다).
    """
    if len(contour) < 3:
        return None
    points = [floor_point_from_pixel(u, v, width_px, height_px, **calibration)
              for u, v in contour]
    if any(point is None for point in points):
        return None
    xs, ys = zip(*points)
    return (min(xs), min(ys), max(xs), max(ys))
