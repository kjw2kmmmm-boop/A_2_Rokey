"""
시계열(CUSUM) + 1D 칼만 필터(면적·속도) 기반 누출 상태 추적 및 50cm 도달 시간(ETA) 예측 모듈.

역할:
- 평소 정상 구간의 면적 흔들림(중앙값 + MAD)을 기준으로 CUSUM 누적합을 계산해 미세 누출을 조기 의심한다.
- 유지 시간 조건(또는 확산 동반 고속 경로)으로 지나가는 미등록 물체·순간 잡음 오경보를 차단한다.
- 2-상태 칼만 필터([면적 m², 속도 m²/s])로 잡음을 제거하고 확산 진행률(%)과 지름 50cm 도달 ETA를 계산한다.
- 로봇 마스킹 가림 구간(occluded=True)에서는 면적을 0으로 넣지 않고 상태를 보류(Hold)한다.
  가림이 풀리면 가려졌던 시간까지 포함해 예측하므로 속도가 튀지 않는다.
- 필터를 둘로 나눈다. 빠른 필터는 면적·확정 판단, 느린 필터는 화면에 보일 번짐 속도·ETA 에 쓴다.
- 한 번에 나타나 더 커지지 않는 변화(서 있는 물체, 조명)는 누출로 확정하지 않고 needs_check 로 알린다.
  '누출 아님'이라는 뜻이 아니다. 받는 쪽은 손목 카메라로 확인해야 한다.
- 여러 탱크가 거의 동시에 변하면 MultiTankLeakTracker.is_global_change() 가 조명·카메라 변화로 알린다.
"""
from collections import deque
from dataclasses import asdict, dataclass
import math
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np

STATE_NORMAL = 'NORMAL'
STATE_SUSPECTED = 'SUSPECTED'
STATE_CONFIRMED_SPREADING = 'CONFIRMED_SPREADING'
STATE_CONFIRMED_MAXED = 'CONFIRMED_MAXED'
STATE_CONFIRMED_STOPPED = 'CONFIRMED_STOPPED'

LEVEL_NONE = 'none'
LEVEL_WEAK = 'weak'
LEVEL_MEDIUM = 'medium'
LEVEL_STRONG = 'strong'

MAD_TO_SIGMA_SCALE = 1.4826
M2_TO_CM2 = 10000.0
M_TO_CM = 100.0
MIN_GROWTH_SAMPLES = 4      # 직선 맞춤에 필요한 최소 측정 수


@dataclass
class TimeSeriesParams:
    """시계열 및 칼만 필터 설정값 (단위 명시)."""

    max_diameter_m: float = 0.50            # 시뮬레이션 최대 누출 지름 (기본 50cm = 0.50m)
    max_reached_ratio: float = 0.90         # 최대 면적의 90%(지름 약 47.4cm) 이상 도달 시 MAXED
    warmup_samples: int = 10                # 정상 기준(중앙값·MAD) 학습용 초기 샘플 수 (2Hz 5초)
    min_noise_m2: float = 0.002             # 시뮬레이션 잡음이 작을 때 과민 반응 방지용 최소 흔들림
    cusum_slack_sigma: float = 0.5          # CUSUM 매 스텝 차감 여유값 (표준편차 배수)
    cusum_threshold: float = 8.0            # CUSUM 의심 경보선 (초과 시 SUSPECTED)
    confirm_hold_sec: float = 5.0           # 의심 상태가 이 시간(초) 이상 유지되면 누출 확정
    fast_confirm_area_m2: float = 0.035     # 강한 누출 빠른 경로 최소 면적 (m²)
    fast_confirm_sec: float = 1.5           # 강한 누출 빠른 확정 유지 시간 (초)
    stopped_rate_cm2ps: float = 2.0         # 이 속도(cm²/s) 미만이면 확산이 멈춘 것으로 간주
    medium_rate_cm2ps: float = 10.0         # 약/중 구분 번짐 속도 기준 (cm²/s)
    strong_rate_cm2ps: float = 22.0         # 중/강 구분 번짐 속도 기준 (cm²/s)
    kalman_process_area_var: float = 1e-6   # 칼만 필터 면적 프로세스 잡음 분산
    kalman_process_rate_var: float = 4e-6   # 칼만 필터 속도 프로세스 잡음 분산
    kalman_meas_var: float = 4e-5           # 칼만 필터 카메라 면적 측정 잡음 분산
    slow_process_rate_var: float = 3e-8     # 느린 필터(표시용 속도) 프로세스 잡음 분산. 작을수록 덜 흔들리고 늦다
    growth_window_sec: float = 30.0         # 커지는 중인지 볼 최근 구간 (의심 시작 뒤의 측정만 쓴다)
    min_growth_m2: float = 0.002            # 위 구간에서 이만큼은 커져야 '번지는 중'
    growth_min_t: float = 4.0               # 기울기가 잡음으로 생길 오차의 이 배수보다 커야 '번지는 중'
    cue_reject_score: float = 0.3           # 단서 점수(leak_timeseries_cues)가 이보다 낮으면 확정을 미룬다
    cue_support_score: float = 0.7          # 이 이상이면 아래 두 값으로 더 빨리 확정한다
    supported_growth_min_t: float = 2.5     # growth_min_t 대신 쓸 값
    supported_hold_sec: float = 3.0         # confirm_hold_sec 대신 쓸 값 (초)
    global_change_window_sec: float = 3.0   # 이 시간 안에 여러 탱크가 함께 의심되면 조명·카메라 변화
    global_change_min_tanks: int = 3        # 함께 변한 탱크가 이 수 이상일 때

    def max_area_m2(self) -> float:
        """최대 지름(m)에 해당하는 원형 바닥 면적(m²)을 반환한다."""
        radius_m = self.max_diameter_m * 0.5
        return math.pi * radius_m * radius_m

    def validate(self) -> None:
        """설정값 범위를 검증한다."""
        if self.max_diameter_m <= 0.0:
            raise ValueError('max_diameter_m 는 0보다 커야 합니다.')
        if not 0.5 <= self.max_reached_ratio <= 1.0:
            raise ValueError('max_reached_ratio 는 0.5~1.0 범위여야 합니다.')
        if self.min_noise_m2 <= 0.0:
            raise ValueError('min_noise_m2 는 0보다 커야 합니다.')
        if self.cusum_threshold <= 0.0 or self.confirm_hold_sec <= 0.0:
            raise ValueError('cusum_threshold 와 confirm_hold_sec 는 0보다 커야 합니다.')
        if self.slow_process_rate_var <= 0.0 or self.growth_window_sec <= 0.0:
            raise ValueError('slow_process_rate_var 와 growth_window_sec 는 0보다 커야 합니다.')
        if self.min_growth_m2 <= 0.0 or self.growth_min_t <= 0.0:
            raise ValueError('min_growth_m2 와 growth_min_t 는 0보다 커야 합니다.')
        if not 0.0 <= self.cue_reject_score < self.cue_support_score <= 1.0:
            raise ValueError('0 <= cue_reject_score < cue_support_score <= 1 이어야 합니다.')
        if self.supported_growth_min_t <= 0.0 or self.supported_hold_sec <= 0.0:
            raise ValueError('supported_growth_min_t 와 supported_hold_sec 는 0보다 커야 합니다.')
        if self.global_change_window_sec <= 0.0 or self.global_change_min_tanks < 2:
            raise ValueError('global_change_window_sec 는 0보다 크고 min_tanks 는 2 이상이어야 합니다.')


@dataclass
class TankLeakStatus:
    """한 사이클 업데이트 후 반환되는 탱크별 누출 추적 결과."""

    tank_id: str
    timestamp_sec: float
    state: str
    raw_area_m2: float
    area_m2: float
    diameter_cm: float
    max_diameter_cm: float
    spread_progress_pct: float
    spread_rate_cm2ps: float
    level: str
    eta_to_max_sec: Optional[float]
    cusum_score: float
    occluded: bool
    needs_check: bool = False   # 변화가 남아 있는데 커지지 않음. 손목 카메라로 확인할 것

    def to_dict(self) -> dict:
        """ROS 2 JSON 토픽이나 CSV 저장용 딕셔너리로 변환한다."""
        data = asdict(self)
        data['raw_area_m2'] = round(self.raw_area_m2, 5)
        data['area_m2'] = round(self.area_m2, 5)
        data['diameter_cm'] = round(self.diameter_cm, 2)
        data['max_diameter_cm'] = round(self.max_diameter_cm, 1)
        data['spread_progress_pct'] = round(self.spread_progress_pct, 1)
        data['spread_rate_cm2ps'] = round(self.spread_rate_cm2ps, 2)
        data['cusum_score'] = round(self.cusum_score, 2)
        if self.eta_to_max_sec is not None:
            data['eta_to_max_sec'] = round(self.eta_to_max_sec, 1)
        return data


class KalmanAreaTracker:
    """
    면적(m²)과 번짐 속도(m²/s)를 동시에 추정하는 2-상태 선형 칼만 필터.

    최대 면적(지름 50cm = 약 0.19635 m²) 도달 시 오버슈트를 막기 위해 상한 클램프를 적용한다.
    """

    def __init__(self, params: TimeSeriesParams, rate_var: Optional[float] = None) -> None:
        """칼만 필터 상태와 공분산을 초기화한다. rate_var 가 없으면 kalman_process_rate_var 를 쓴다."""
        self._params = params
        self._rate_var = params.kalman_process_rate_var if rate_var is None else rate_var
        self._max_area = params.max_area_m2()
        self.area_m2: float = 0.0
        self.rate_m2ps: float = 0.0
        self._p00: float = 5e-4
        self._p01: float = 0.0
        self._p10: float = 0.0
        self._p11: float = 5e-4
        self._initialized: bool = False

    def reset(self) -> None:
        """필터 상태를 0으로 초기화한다."""
        self.area_m2 = 0.0
        self.rate_m2ps = 0.0
        self._p00, self._p01, self._p10, self._p11 = 5e-4, 0.0, 0.0, 5e-4
        self._initialized = False

    def hold(self) -> None:
        """로봇 가림(occluded) 구간에서는 추정값을 바꾸지 않고 그대로 유지한다."""
        return

    def update(self, measured_area_m2: float, dt_sec: float) -> None:
        """새 측정 면적(m²)과 경과 시간(s)으로 예측 및 보정을 수행한다."""
        clamped_meas = min(self._max_area, max(0.0, float(measured_area_m2)))
        if not self._initialized or dt_sec <= 0.0:
            self.area_m2 = clamped_meas
            self.rate_m2ps = 0.0
            self._initialized = True
            return

        pred_area = min(self._max_area, max(0.0, self.area_m2 + self.rate_m2ps * dt_sec))
        pred_rate = self.rate_m2ps

        np00 = (
            self._p00
            + dt_sec * (self._p10 + self._p01)
            + (dt_sec * dt_sec) * self._p11
            + self._params.kalman_process_area_var
        )
        np01 = self._p01 + dt_sec * self._p11
        np10 = self._p10 + dt_sec * self._p11
        np11 = self._p11 + self._rate_var

        innovation = clamped_meas - pred_area
        denom = np00 + self._params.kalman_meas_var
        gain_area = np00 / denom
        gain_rate = np10 / denom

        self.area_m2 = min(self._max_area, max(0.0, pred_area + gain_area * innovation))
        self.rate_m2ps = pred_rate + gain_rate * innovation

        if self.area_m2 >= self._max_area * 0.995 and self.rate_m2ps > 0.0:
            self.rate_m2ps *= 0.4

        self._p00 = (1.0 - gain_area) * np00
        self._p01 = (1.0 - gain_area) * np01
        self._p10 = np10 - gain_rate * np00
        self._p11 = np11 - gain_rate * np01


class TankLeakTimeSeries:
    """단일 탱크의 시계열 누출 감지기 (CUSUM + 유지 시간 + 칼만 필터 + 50cm ETA)."""

    def __init__(self, tank_id: str, params: Optional[TimeSeriesParams] = None) -> None:
        """탱크 식별자와 파라미터로 시계열 추적기를 생성한다."""
        self.tank_id = tank_id
        self.params = params or TimeSeriesParams()
        self.params.validate()
        self._kalman = KalmanAreaTracker(self.params)
        self._slow = KalmanAreaTracker(self.params, self.params.slow_process_rate_var)
        self._recent: Deque[Tuple[float, float]] = deque()   # (시각 s, 면적 m²), 가린 구간 제외
        self.suspect_started_sec: Optional[float] = None     # 이번 의심이 시작된 시각
        self._warmup_buf: List[float] = []
        self.baseline_median_m2: float = 0.0
        self.baseline_noise_m2: float = self.params.min_noise_m2
        self._baseline_ready: bool = False

        self.cusum_g: float = 0.0
        self._suspect_since_sec: Optional[float] = None
        self._fast_since_sec: Optional[float] = None
        self._fast_anchor_area_m2: float = 0.0
        self.confirmed: bool = False
        self._cue_score: Optional[float] = None
        self._was_rejected_large: bool = False
        self._grow_after_sec: float = -math.inf       # 이 시각 전의 증가는 누출의 성장으로 치지 않는다
        self._last_time_sec: Optional[float] = None   # 마지막으로 실제 측정한 시각
        self._last_call_sec: float = 0.0              # 가린 구간을 포함해 마지막으로 불린 시각
        self._last_status: Optional[TankLeakStatus] = None

    def set_baseline(self, median_m2: float, noise_m2: float) -> None:
        """평소 중앙값과 흔들림(표준편차 상당값)을 직접 지정한다."""
        self.baseline_median_m2 = max(0.0, float(median_m2))
        self.baseline_noise_m2 = max(self.params.min_noise_m2, float(noise_m2))
        self._baseline_ready = True

    def reset(self) -> None:
        """방제 완료 또는 탱크 교체 후 상태를 초기화한다."""
        self._kalman.reset()
        self._slow.reset()
        self._recent.clear()
        self.suspect_started_sec = None
        self._warmup_buf.clear()
        self._baseline_ready = False
        self.cusum_g = 0.0
        self._suspect_since_sec = None
        self._fast_since_sec = None
        self._fast_anchor_area_m2 = 0.0
        self.confirmed = False
        self._cue_score = None
        self._grow_after_sec = -math.inf
        self._was_rejected_large = False
        self._last_time_sec = None
        self._last_status = None

    def update(
        self,
        timestamp_sec: float,
        measured_area_m2: float,
        occluded: bool = False,
        instant_confirmed: bool = False,
        cue_score: Optional[float] = None,
    ) -> TankLeakStatus:
        """
        한 사이클의 면적(m²)을 입력받아 최신 상태와 속도·ETA를 반환한다.

        cue_score: LeakCueTracker 의 점수(0~1). None 이면 면적만으로 판단한다.
        """
        self._cue_score = cue_score
        dt_sec = (
            0.0 if self._last_time_sec is None
            else max(0.0, timestamp_sec - self._last_time_sec)
        )

        if occluded:
            # _last_time_sec 를 그대로 둬, 다시 보일 때 가려졌던 시간만큼 예측하게 한다
            self._kalman.hold()
            if self._suspect_since_sec is not None:
                self._suspect_since_sec += timestamp_sec - self._last_call_sec
            self._last_call_sec = timestamp_sec
            return self._build_status(timestamp_sec, raw_area_m2=measured_area_m2, occluded=True)

        self._last_time_sec = self._last_call_sec = timestamp_sec
        clean_area = max(0.0, float(measured_area_m2))
        self._kalman.update(clean_area, dt_sec)
        self._slow.update(clean_area, dt_sec)
        self._recent.append((timestamp_sec, clean_area))
        while timestamp_sec - self._recent[0][0] > self.params.growth_window_sec:
            self._recent.popleft()

        if not self._baseline_ready:
            if clean_area < self.params.fast_confirm_area_m2:
                self._warmup_buf.append(clean_area)
            if len(self._warmup_buf) >= self.params.warmup_samples:
                arr = np.asarray(self._warmup_buf, dtype=np.float64)
                med = float(np.median(arr))
                mad = float(np.median(np.abs(arr - med))) * MAD_TO_SIGMA_SCALE
                self.set_baseline(med, mad)

        z_score = (clean_area - self.baseline_median_m2) / self.baseline_noise_m2
        clipped_z = min(6.0, z_score)
        self.cusum_g = min(
            30.0, max(0.0, self.cusum_g + clipped_z - self.params.cusum_slack_sigma)
        )

        is_currently_elevated = z_score >= 1.0
        if not self.confirmed and not is_currently_elevated:
            self.cusum_g *= 0.5

        if self._cue_rejects():
            # 물체가 들어오며 커진 면적이, 멈춘 뒤에 '번졌다'로 계산되지 않게 여기서부터 다시 본다
            self._grow_after_sec = timestamp_sec
            # 누출도 처음 보인 순간은 '한 번에 나타난 것'이라 잠깐 어긋난다. 그때는 작으므로 구분된다
            self._was_rejected_large |= clean_area >= self.params.fast_confirm_area_m2
            self._fast_since_sec = None

        if clean_area >= self.params.fast_confirm_area_m2:
            if self._fast_since_sec is None:
                self._fast_since_sec = timestamp_sec
                self._fast_anchor_area_m2 = clean_area
            elif (timestamp_sec - self._fast_since_sec) >= self.params.fast_confirm_sec:
                grew_since_entry = (
                    (clean_area - self._fast_anchor_area_m2) >= 0.008
                    and self._is_growing(self._fast_since_sec)
                )
                # 단서가 있으면 크기만으로 확정하지 않는다. 커지지 않는 큰 변화는 needs_check 로 남는다
                near_max = (self._cue_score is None
                            and clean_area >= self.params.max_area_m2() * 0.85)
                if (grew_since_entry or near_max) and not self._cue_rejects():
                    self.confirmed = True
        else:
            self._fast_since_sec = None
            self._fast_anchor_area_m2 = 0.0

        if self.cusum_g > self.params.cusum_threshold and is_currently_elevated:
            if self._suspect_since_sec is None:
                self._suspect_since_sec = timestamp_sec
                self.suspect_started_sec = timestamp_sec
            elif (timestamp_sec - self._suspect_since_sec) >= self._hold_sec():
                if self._is_growing(self._suspect_since_sec) and not self._cue_rejects():
                    self.confirmed = True
        else:
            self._suspect_since_sec = None
            self.suspect_started_sec = None

        if instant_confirmed:
            self.confirmed = True

        return self._build_status(timestamp_sec, raw_area_m2=clean_area, occluded=False)

    def _cue_rejects(self) -> bool:
        return self._cue_score is not None and self._cue_score < self.params.cue_reject_score

    def _cue_supports(self) -> bool:
        # 큰 면적으로 어긋난 적이 있으면 완화하지 않는다. 멈춘 물체는 마스크 잡음만으로 오래 뒤에 확정될 수 있다
        return (self._cue_score is not None and self._cue_score >= self.params.cue_support_score
                and not self._was_rejected_large)

    def _hold_sec(self) -> float:
        return (self.params.supported_hold_sec if self._cue_supports()
                else self.params.confirm_hold_sec)

    def _is_growing(self, since_sec: float) -> bool:
        """
        since_sec 이후 면적이 잡음으로 보기 어려울 만큼 계속 커졌는지.

        직선을 맞춰 기울기를 표준오차로 나눈 값(t)으로 본다. 한 번에 뛰고 그대로인 변화는 기울기가 0 이다.
        """
        since_sec = max(since_sec, self._grow_after_sec)
        samples = [(time_sec, area) for time_sec, area in self._recent if time_sec >= since_sec]
        if len(samples) < MIN_GROWTH_SAMPLES:
            return False
        times, areas = np.asarray(samples).T
        centered = times - times.mean()
        spread = float(centered @ centered)
        if spread <= 0.0:
            return False
        slope = float(centered @ areas) / spread
        residual = areas - areas.mean() - slope * centered
        noise = max(self.baseline_noise_m2,
                    math.sqrt(float(residual @ residual) / (len(samples) - 2)))
        growth = slope * float(times[-1] - times[0])
        min_t = (self.params.supported_growth_min_t if self._cue_supports()
                 else self.params.growth_min_t)
        return (growth >= self.params.min_growth_m2
                and slope * math.sqrt(spread) >= min_t * noise)

    def _build_status(
        self, timestamp_sec: float, raw_area_m2: float, occluded: bool
    ) -> TankLeakStatus:
        """현재 칼만 추정치와 확정 여부로 상태·진행률·ETA를 조립한다."""
        max_area = self.params.max_area_m2()
        est_area = self._kalman.area_m2
        rate_m2ps = max(0.0, self._slow.rate_m2ps)
        rate_cm2ps = rate_m2ps * M2_TO_CM2

        diameter_m = math.sqrt((4.0 * est_area) / math.pi) if est_area > 0.0 else 0.0
        diameter_cm = diameter_m * M_TO_CM
        max_diameter_cm = self.params.max_diameter_m * M_TO_CM
        progress_pct = min(100.0, (est_area / max_area) * 100.0)

        if self.confirmed:
            if progress_pct >= (self.params.max_reached_ratio * 100.0):
                state = STATE_CONFIRMED_MAXED
                eta_sec: Optional[float] = 0.0
            elif rate_cm2ps < self.params.stopped_rate_cm2ps:
                state = STATE_CONFIRMED_STOPPED
                eta_sec = None
            else:
                state = STATE_CONFIRMED_SPREADING
                rem_area = max(0.0, max_area - est_area)
                eta_sec = rem_area / max(rate_m2ps, 1e-6)
        elif self.cusum_g > self.params.cusum_threshold:
            state = STATE_SUSPECTED
            eta_sec = (
                max(0.0, max_area - est_area) / rate_m2ps
                if rate_cm2ps >= self.params.stopped_rate_cm2ps
                else None
            )
        else:
            state = STATE_NORMAL
            eta_sec = None

        level = self._classify_level(state, rate_cm2ps, progress_pct)
        status = TankLeakStatus(
            tank_id=self.tank_id,
            timestamp_sec=timestamp_sec,
            state=state,
            raw_area_m2=raw_area_m2,
            area_m2=est_area,
            diameter_cm=diameter_cm,
            max_diameter_cm=max_diameter_cm,
            spread_progress_pct=progress_pct,
            spread_rate_cm2ps=rate_cm2ps,
            level=level,
            eta_to_max_sec=eta_sec,
            cusum_score=self.cusum_g,
            occluded=occluded,
            needs_check=(
                not self.confirmed and self._suspect_since_sec is not None
                and timestamp_sec - self._suspect_since_sec >= self.params.confirm_hold_sec),
        )
        self._last_status = status
        return status

    def _classify_level(self, state: str, rate_cm2ps: float, progress_pct: float) -> str:
        """번짐 속도와 최대 확산 도달 여부에 따라 위험도를 분류한다."""
        if state == STATE_NORMAL:
            return LEVEL_NONE
        if state == STATE_CONFIRMED_MAXED or rate_cm2ps >= self.params.strong_rate_cm2ps:
            return LEVEL_STRONG
        if rate_cm2ps >= self.params.medium_rate_cm2ps or progress_pct >= 50.0:
            return LEVEL_MEDIUM
        return LEVEL_WEAK


class MultiTankLeakTracker:
    """여러 탱크를 동시에 추적하고 로봇 출동 긴급도 순위를 계산한다."""

    def __init__(
        self, tank_ids: List[str], params: Optional[TimeSeriesParams] = None
    ) -> None:
        """감시 대상 탱크 목록으로 다중 추적기를 초기화한다."""
        self.params = params or TimeSeriesParams()
        self.trackers: Dict[str, TankLeakTimeSeries] = {
            tid: TankLeakTimeSeries(tid, self.params) for tid in tank_ids
        }
        self.latest_statuses: Dict[str, TankLeakStatus] = {}

    def update_tank(
        self,
        tank_id: str,
        timestamp_sec: float,
        measured_area_m2: float,
        occluded: bool = False,
        instant_confirmed: bool = False,
        cue_score: Optional[float] = None,
    ) -> TankLeakStatus:
        """지정한 탱크의 측정값을 업데이트하고 최신 상태를 반환한다."""
        if tank_id not in self.trackers:
            self.trackers[tank_id] = TankLeakTimeSeries(tank_id, self.params)
        status = self.trackers[tank_id].update(
            timestamp_sec=timestamp_sec,
            measured_area_m2=measured_area_m2,
            occluded=occluded,
            instant_confirmed=instant_confirmed,
            cue_score=cue_score,
        )
        self.latest_statuses[tank_id] = status
        return status

    def is_global_change(self) -> bool:
        """
        여러 탱크가 거의 동시에 변하기 시작했는지 (조명·카메라 변화 의심).

        알림일 뿐이다. 실제 누출이 섞여 있을 수 있어 탱크별 판정은 바꾸지 않는다.
        """
        starts = sorted(tracker.suspect_started_sec for tracker in self.trackers.values()
                        if tracker.suspect_started_sec is not None)
        need = self.params.global_change_min_tanks
        return any(last - first <= self.params.global_change_window_sec
                   for first, last in zip(starts, starts[need - 1:]))

    def get_priority_queue(self) -> List[TankLeakStatus]:
        """긴급한 순서(MAXED -> 짧은 ETA SPREADING -> STOPPED -> SUSPECTED)로 정렬해 반환한다."""
        rank_map = {
            STATE_CONFIRMED_MAXED: 0,
            STATE_CONFIRMED_SPREADING: 1,
            STATE_CONFIRMED_STOPPED: 2,
            STATE_SUSPECTED: 3,
        }
        active = [s for s in self.latest_statuses.values() if s.state in rank_map]
        active.sort(
            key=lambda s: (
                rank_map[s.state],
                s.eta_to_max_sec if s.eta_to_max_sec is not None else 9999.0,
                -s.area_m2,
            )
        )
        return active
