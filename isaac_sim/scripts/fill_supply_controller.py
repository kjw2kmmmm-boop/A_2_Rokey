"""Isaac 시뮬레이션 스텝에서 사용할 A/B 주입 공급 제어기."""

from dataclasses import dataclass
from enum import Enum

from solvent.facility.fill_model import (
    advance_volume_l,
    DEFAULT_FILL_RATE_LPS,
    DEFAULT_TARGET_VOLUME_L,
    is_finite_number,
    validate_volume_l,
)


class SupplyState(Enum):
    """실행 중인 시뮬레이션 공급의 관측 상태."""

    UNKNOWN = 'UNKNOWN'
    FLOWING = 'FLOWING'
    STOPPED = 'STOPPED'


@dataclass(frozen=True)
class SupplyObservation:
    """시뮬레이션 스텝 적용 후 읽는 작업장별 공급 상태와 주입량(L)."""

    station_id: str
    state: SupplyState
    volume_l: float


class StationSupply:
    """한 작업장의 주입량과 공급 차단을 Isaac 실행 스텝에서 갱신한다."""

    def __init__(self, station_id: str, initial_volume_l: float = 0.0) -> None:
        if station_id not in ('A', 'B'):
            raise ValueError('작업장은 A 또는 B여야 합니다.')
        self._station_id = station_id
        self._volume_l = validate_volume_l(initial_volume_l)
        self._target_l = DEFAULT_TARGET_VOLUME_L
        self._state = SupplyState.UNKNOWN
        self._cutoff_pending = False

    def begin_fill(self, *, pipe_connected: bool,
                   target_l: float = DEFAULT_TARGET_VOLUME_L) -> None:
        """배관 연결이 확인된 경우 현재량부터 명시적으로 주입을 시작한다."""
        target_l = validate_volume_l(target_l)
        if (pipe_connected is not True or self._cutoff_pending
                or self._state is not SupplyState.STOPPED
                or target_l <= self._volume_l):
            raise ValueError('정지·배관 연결·잔여량이 확인되어야 주입할 수 있습니다.')
        self._target_l = target_l
        self._state = SupplyState.FLOWING

    def request_cutoff(self) -> None:
        """차단을 접수한다. 공급 정지는 다음 실행 스텝에서 관측한다."""
        self._cutoff_pending = True

    def step(self, dt_sec: float, *, pipe_connected: bool | None) -> SupplyObservation:
        """실행 스텝의 초 단위 경과를 반영하고 최신 공급 상태를 반환한다."""
        if not is_finite_number(dt_sec) or dt_sec <= 0.0:
            raise ValueError('Isaac 실행 스텝은 유한한 양수여야 합니다.')
        if self._cutoff_pending or pipe_connected is not True:
            self._state = SupplyState.STOPPED
            self._cutoff_pending = False
        elif self._state is SupplyState.UNKNOWN:
            self._state = SupplyState.STOPPED
        elif self._state is SupplyState.FLOWING:
            self._volume_l = advance_volume_l(
                self._volume_l, self._target_l, DEFAULT_FILL_RATE_LPS, dt_sec)
            if self._volume_l >= self._target_l:
                self._state = SupplyState.STOPPED
        return self.observe()

    def observe(self) -> SupplyObservation:
        """명령 접수와 구분되는 현재 공급 상태를 읽는다."""
        return SupplyObservation(self._station_id, self._state, self._volume_l)

    def remaining_fill_sec(self) -> float | None:
        """현재 흐름의 목표 도달까지 예상 시간(초)을 반환한다."""
        if self._state is not SupplyState.FLOWING:
            return None
        return (self._target_l - self._volume_l) / DEFAULT_FILL_RATE_LPS
