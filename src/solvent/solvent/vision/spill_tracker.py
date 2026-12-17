"""
CV 유출 감지를 사건으로 묶고 오염 영역과 진입 가능 여부를 관리한다 (PKG-06 Mock).

ROS 비의존 순수 모듈이다. 근거는 SYSTEM_ARCHITECTURE A06, MODULE_INTERFACE_SPEC I07,
IMPLEMENTATION_TASKS T06이다.

- 열린 사건의 영역(여유 포함)과 겹치는 감지는 그 사건에 묶고 영역을 누적(합집합)한다.
  부분 시야 카메라가 영역을 줄이지 못한다. 영역 축소는 CV 전체 영역 갱신
  (`update_region`)과 재확인 REMAIN에서만 한다.
- 진입 판정은 닫히지 않은 모든 사건(추가 유출 포함)의 영역을 합쳐서 한다. 하나라도
  오래됐으면 판단 불가(UNKNOWN)로 진입 금지다.
- 차체 외곽과 오염 경계 사이 여유는 최소 0.1 m(A06)다. 적재물 외곽은 호출자가
  footprint에 포함한다.
- 영역은 CV 재확인 CLEAN으로만 지운다. UNKNOWN은 CLEAN도 신선도 갱신도 아니다.
  시뮬레이터 reset이나 참값으로 지우지 않는다.
- 보고 시각은 `now - region_max_age_sec <= stamp <= now + future_tolerance_sec`
  범위만 받는다. 닫힌 유출을 닫기 전에 찍힌 지연 감지는 새 사건으로 열지 않는다.
- 시뮬레이터 유출 참값(SimSpillTruth)은 평가 기록용이며 감지·판정에 쓰지 않는다.
- HOLD 등으로 대응이 끝나면 Reset(PKG-09)에서 새 run_id의 추적기를 만든다.

영역 표현(CV 계약 미정)은 지정 프레임의 축 정렬 사각형(m) 목록으로 둔다.
"""

from dataclasses import dataclass, field
from enum import auto, Enum
from math import isfinite
from typing import Optional

# A06 Weak/Medium/Strong 방울 수(/s). 시뮬레이터 유출 모델 설정값으로 평가 기록에만 쓴다.
SEVERITY_DROPS_PER_SEC = {'Weak': 1.0, 'Medium': 5.0, 'Strong': 50.0}

# A06 차체 외곽–오염 경계 100 mm. 안전 기준이라 이보다 작은 값은 받지 않는다.
MIN_CLEARANCE_M = 0.1


def _finite(value: object) -> bool:
    return not isinstance(value, bool) and isinstance(value, (int, float)) and isfinite(value)


# 열린 사건에 이미 반영된 event_id가 다시 왔을 때의 reason. 코어가 재감지와 구분하는 데 쓴다.
DUPLICATE_EVENT = '중복 event_id'


@dataclass(frozen=True)
class Box:
    """프레임 기준 축 정렬 사각형. 좌표는 m이다."""

    x_min_m: float
    y_min_m: float
    x_max_m: float
    y_max_m: float

    def __post_init__(self) -> None:
        """좌표가 유한하고 최소값이 최대값보다 크지 않은지 검증한다."""
        values = (self.x_min_m, self.y_min_m, self.x_max_m, self.y_max_m)
        if not all(_finite(value) for value in values):
            raise ValueError(f'사각형 좌표는 유한한 숫자여야 합니다: {values}')
        if self.x_min_m > self.x_max_m or self.y_min_m > self.y_max_m:
            raise ValueError(f'사각형 최소값이 최대값보다 큽니다: {values}')

    def inflated(self, margin_m: float) -> 'Box':
        """사방으로 margin_m(m)만큼 넓힌 사각형."""
        return Box(self.x_min_m - margin_m, self.y_min_m - margin_m,
                   self.x_max_m + margin_m, self.y_max_m + margin_m)

    def intersects(self, other: 'Box') -> bool:
        """경계가 닿는 경우도 겹친 것으로 본다(안전 쪽)."""
        return (self.x_min_m <= other.x_max_m and other.x_min_m <= self.x_max_m
                and self.y_min_m <= other.y_max_m and other.y_min_m <= self.y_max_m)


def _valid_regions(regions: object) -> bool:
    return isinstance(regions, tuple) and bool(regions) and all(
        isinstance(region, Box) for region in regions)


class AreaVerdict(Enum):
    """CV 재확인 결과 후보(I07). 임계값은 미정이다."""

    CLEAN = auto()
    REMAIN = auto()
    UNKNOWN = auto()


class Entry(Enum):
    """진입 판정. UNKNOWN은 진입 금지와 같게 다룬다."""

    ALLOWED = auto()
    BLOCKED = auto()
    UNKNOWN = auto()


@dataclass(frozen=True)
class Detection:
    """CCTV 한 건의 감지 보고. stamp는 s, regions는 frame_id 기준 사각형 튜플이다."""

    event_id: str
    camera_id: str
    zone: str
    frame_id: str
    stamp_sec: float
    regions: tuple[Box, ...]


@dataclass(frozen=True)
class DetectionResult:
    """감지 반영 결과. accepted가 False면 reason에 거부 이유가 있다."""

    accepted: bool
    incident_id: Optional[str]
    is_new: bool
    reason: str


@dataclass(frozen=True)
class SimSpillTruth:
    """시뮬레이터 유출 참값. 평가 기록 전용이며 CV 판정을 대체하지 않는다."""

    severity: str
    origin_xy_m: tuple[float, float]
    start_sim_sec: float
    tank_id: Optional[str] = None

    def __post_init__(self) -> None:
        """강도 이름과 좌표·시각을 검증한다."""
        if self.severity not in SEVERITY_DROPS_PER_SEC:
            raise ValueError(f'강도는 {tuple(SEVERITY_DROPS_PER_SEC)} 중 하나여야 합니다.')
        if not all(_finite(value) for value in (*self.origin_xy_m, self.start_sim_sec)):
            raise ValueError('원점과 시작 시각은 유한한 숫자여야 합니다.')

    @property
    def drops_per_sec(self) -> float:
        """설정 강도의 방울 수(/s)."""
        return SEVERITY_DROPS_PER_SEC[self.severity]


@dataclass
class _Incident:
    incident_id: str
    zone: str
    regions: tuple[Box, ...]
    region_stamp_sec: float
    event_keys: set[tuple[str, str]]
    footprint: tuple[Box, ...]  # 열린 동안 관측된 모든 영역. 지연 감지 판별용.
    clean_confirmed: bool = False
    closed_stamp_sec: Optional[float] = None
    camera_ids: set[str] = field(default_factory=set)
    origin: Optional[Detection] = None


class SpillTracker:
    """단일 실행의 유출 사건과 오염 영역. 직렬 이벤트 처리기에서 호출한다."""

    def __init__(
        self, run_id: str, frame_id: str, region_max_age_sec: float,
        clearance_m: float = MIN_CLEARANCE_M, future_tolerance_sec: float = 0.5,
        closed_event_memory_sec: Optional[float] = None,
    ) -> None:
        """
        추적 조건을 받는다.

        실행 ID, 영역 프레임, 영역 유효기간(s), 차체 여유(m, 0.1 이상),
        카메라 시계 차이를 감안해 허용하는 미래 시각 여유(s)다.
        closed_event_memory_sec는 닫힌 사건의 event_id를 재발행으로 보고 무시하는 시간(s)이다.
        None이면 실행이 끝날 때까지 기억한다.
        """
        if closed_event_memory_sec is not None and (
                not _finite(closed_event_memory_sec) or closed_event_memory_sec <= 0):
            raise ValueError('닫힌 사건 event_id 기억 시간은 양의 유한값이어야 합니다.')
        self._closed_event_memory_sec = closed_event_memory_sec
        if not _finite(region_max_age_sec) or region_max_age_sec <= 0:
            raise ValueError('영역 유효기간은 양의 유한값이어야 합니다.')
        if not _finite(clearance_m) or clearance_m < MIN_CLEARANCE_M:
            raise ValueError(f'여유 거리는 {MIN_CLEARANCE_M} m 이상이어야 합니다.')
        if not _finite(future_tolerance_sec) or future_tolerance_sec < 0:
            raise ValueError('미래 시각 여유는 0 이상의 유한값이어야 합니다.')
        if not isinstance(frame_id, str) or not frame_id:
            raise ValueError('영역 프레임 이름이 필요합니다.')
        self.run_id = run_id
        self.frame_id = frame_id
        self._region_max_age_sec = region_max_age_sec
        self._future_tolerance_sec = future_tolerance_sec
        self.clearance_m = clearance_m
        self._incidents: dict[str, _Incident] = {}
        self._active_id: Optional[str] = None
        self._next_number = 1
        self.sim_truth: Optional[SimSpillTruth] = None

    # ---- 조회 ------------------------------------------------------------
    @property
    def active_incident(self) -> Optional[str]:
        """현재 대응 중인 사건 ID. 닫히면 남은 열린 사건 중 가장 먼저 열린 사건이 된다."""
        return self._active_id

    @property
    def open_incidents(self) -> tuple[str, ...]:
        """닫히지 않은 사건 ID들(열린 순서)."""
        return tuple(incident_id for incident_id, incident in self._incidents.items()
                     if incident.closed_stamp_sec is None)

    def is_clean(self, incident_id: str) -> bool:
        """해당 사건이 열려 있고 마지막 CV 재확인이 CLEAN이면 True."""
        incident = self._open(incident_id)
        return incident is not None and incident.clean_confirmed

    def origin_detection(self, incident_id: str) -> Optional[Detection]:
        """사건을 처음 만든 감지. 뒤늦은 다른 CCTV 이벤트로 바꾸지 않는다."""
        incident = self._open(incident_id)
        return None if incident is None else incident.origin

    def inspection_regions(self, incident_id: str) -> tuple[Box, ...]:
        """열린 사건의 현재 오염 영역을 여유 거리 없이 반환한다."""
        incident = self._open(incident_id)
        return () if incident is None else incident.regions

    def record_sim_truth(self, truth: SimSpillTruth) -> None:
        """평가용 시뮬레이터 참값을 기록한다. 사건·영역 판단에는 쓰지 않는다."""
        self.sim_truth = truth

    def _open(self, incident_id: object) -> Optional[_Incident]:
        incident = self._incidents.get(incident_id) if isinstance(incident_id, str) else None
        return incident if incident is not None and incident.closed_stamp_sec is None else None

    def _stamp_ok(self, stamp_sec: object, now_sec: float) -> bool:
        return _finite(stamp_sec) and (
            now_sec - self._region_max_age_sec <= stamp_sec
            <= now_sec + self._future_tolerance_sec)

    # ---- 감지 --------------------------------------------------------------
    def report_detection(self, detection: Detection, now_sec: float) -> DetectionResult:
        """
        CCTV 감지를 사건에 반영한다.

        같은 카메라의 같은 event_id는 중복이다(열린 사건이면 accepted=True, 닫힌 사건의 같은
        자리면 거절). 열린 사건 영역(여유 포함)과
        겹치면 그 사건에 영역을 누적한다. 겹치지 않으면 새 사건이며, 활성 사건이 있으면
        추가 유출로 보고된다(감독기가 HOLD로 처리한다).
        """
        if not _finite(now_sec):
            raise ValueError('현재 시각은 유한한 숫자여야 합니다.')
        rejected = self._validate(detection, now_sec)
        if rejected is not None:
            return DetectionResult(False, None, False, rejected)
        key = (detection.camera_id, detection.event_id)
        open_incidents = [self._incidents[i] for i in self.open_incidents]
        for incident in open_incidents:
            if key in incident.event_keys:
                return DetectionResult(True, incident.incident_id, False, DUPLICATE_EVENT)
        for incident in self._incidents.values():
            # 닫힌 사건의 event_id가 같은 자리에서 다시 오면(CV 재발행, rosbridge 재연결) 새 유출로
            # 보지 않는다. 다른 자리면 카메라가 ID를 다시 쓴 새 유출일 수 있어 아래에서 받는다.
            if (incident.closed_stamp_sec is not None and key in incident.event_keys
                    and self._overlaps(incident.footprint, detection.regions)
                    and (self._closed_event_memory_sec is None
                         or detection.stamp_sec - incident.closed_stamp_sec
                         <= self._closed_event_memory_sec)):
                return DetectionResult(False, None, False,
                                       f'[incident={incident.incident_id}] 종료된 사건의 중복 event_id')
        for incident in open_incidents:
            if self._overlaps(incident.footprint + incident.regions, detection.regions):
                incident.event_keys.add(key)
                incident.camera_ids.add(detection.camera_id)
                incident.regions = incident.regions + detection.regions
                incident.footprint = incident.footprint + detection.regions
                incident.region_stamp_sec = max(incident.region_stamp_sec, detection.stamp_sec)
                incident.clean_confirmed = False
                return DetectionResult(True, incident.incident_id, False, '같은 유출 다중 감지')
        for incident in self._incidents.values():
            if (incident.closed_stamp_sec is not None
                    and detection.stamp_sec <= incident.closed_stamp_sec
                    and self._overlaps(incident.footprint, detection.regions)):
                return DetectionResult(False, None, False,
                                       f'[incident={incident.incident_id}] 종료 전 촬영된 지연 감지')
        incident_id = f'{self.run_id}-spill-{self._next_number}'
        self._next_number += 1
        self._incidents[incident_id] = _Incident(
            incident_id, detection.zone, detection.regions, detection.stamp_sec, {key},
            detection.regions, camera_ids={detection.camera_id}, origin=detection)
        if self._active_id is None:
            self._active_id = incident_id
            return DetectionResult(True, incident_id, True, '새 유출')
        return DetectionResult(True, incident_id, True, '활성 사건과 다른 추가 유출')

    def _validate(self, detection: object, now_sec: float) -> Optional[str]:
        if not isinstance(detection, Detection):
            return '감지 형식 오류'
        if detection.frame_id != self.frame_id:
            return f'프레임 불일치: {detection.frame_id} != {self.frame_id}'
        if not self._stamp_ok(detection.stamp_sec, now_sec):
            return '시각 오류 또는 오래된 감지'
        if not all(isinstance(value, str) and value
                   for value in (detection.event_id, detection.camera_id)):
            return 'event_id 또는 camera_id 없음'
        if not _valid_regions(detection.regions):
            return '영역 형식 오류'
        return None

    def _overlaps(self, known: tuple[Box, ...], regions: tuple[Box, ...]) -> bool:
        return any(region.intersects(box.inflated(self.clearance_m))
                   for region in regions for box in known)

    # ---- 영역·재확인 ----------------------------------------------------------
    def update_region(
        self, incident_id: str, frame_id: str, stamp_sec: float,
        regions: tuple[Box, ...], now_sec: float,
    ) -> bool:
        """CV가 보고한 현재 전체 오염 영역으로 교체한다. 열린 사건의 더 최신 보고만 받는다."""
        incident = self._open(incident_id)
        if (incident is None or frame_id != self.frame_id or not _finite(now_sec)
                or not self._stamp_ok(stamp_sec, now_sec)
                or stamp_sec <= incident.region_stamp_sec or not _valid_regions(regions)):
            return False
        incident.regions = regions
        incident.footprint = incident.footprint + regions
        incident.region_stamp_sec = stamp_sec
        incident.clean_confirmed = False
        return True

    def verify_area(
        self, incident_id: str, frame_id: str, stamp_sec: float, verdict: AreaVerdict,
        now_sec: float, remaining: tuple[Box, ...] = (),
    ) -> bool:
        """
        CV 재확인 결과를 반영한다. CLEAN일 때만 영역을 지운다.

        REMAIN이면 남은 영역으로 교체한다. UNKNOWN은 CLEAN 확인을 취소하고 영역과
        신선도는 그대로 둔다(판정 불가로 영역을 되살리지 않는다).
        """
        incident = self._open(incident_id)
        if (incident is None or frame_id != self.frame_id or not _finite(now_sec)
                or not self._stamp_ok(stamp_sec, now_sec)
                or stamp_sec <= incident.region_stamp_sec):
            return False
        if verdict == AreaVerdict.UNKNOWN:
            incident.clean_confirmed = False
            return True
        if verdict == AreaVerdict.CLEAN:
            incident.regions = ()
            incident.clean_confirmed = True
        elif verdict == AreaVerdict.REMAIN and _valid_regions(remaining):
            incident.regions = remaining
            incident.footprint = incident.footprint + remaining
            incident.clean_confirmed = False
        else:
            return False
        incident.region_stamp_sec = stamp_sec
        return True

    def close_incident(self, incident_id: str, operator_confirmed: bool = False) -> bool:
        """
        CV CLEAN이 확인된 열린 사건을 닫는다.

        operator_confirmed=True는 운영자가 현장을 직접 확인하고 닫는 경우로, CV CLEAN 없이
        닫는다(비상정지 뒤 정상 복구 경로가 끊겼을 때만 쓴다).
        활성 사건을 닫으면 남은 열린 사건 중 가장 먼저 열린 사건을 활성으로 올린다.
        """
        incident = self._open(incident_id)
        if incident is None or not (incident.clean_confirmed or operator_confirmed is True):
            return False
        incident.closed_stamp_sec = incident.region_stamp_sec
        if incident_id == self._active_id:
            remaining = self.open_incidents
            self._active_id = remaining[0] if remaining else None
        return True

    # ---- 진입 판정 -----------------------------------------------------------
    def contamination(self, now_sec: float) -> Optional[tuple[Box, ...]]:
        """
        진입 금지 영역(모든 열린 사건의 오염 + 여유)을 반환한다.

        열린 사건이 없으면 빈 튜플이다. CLEAN이 확인된 사건은 영역이 없으므로 신선도와
        무관하게 기여하지 않는다. 남은 영역이 있는 사건 중 하나라도 보고가 오래됐거나
        미래 시각이면 판단할 수 없어 None이다.
        """
        if not _finite(now_sec):
            raise ValueError('현재 시각은 유한한 숫자여야 합니다.')
        zones: list[Box] = []
        for incident_id in self.open_incidents:
            incident = self._incidents[incident_id]
            if incident.clean_confirmed:
                continue
            if not self._stamp_ok(incident.region_stamp_sec, now_sec):
                return None
            zones.extend(region.inflated(self.clearance_m) for region in incident.regions)
        return tuple(zones)

    def entry(self, now_sec: float, footprint: Box) -> Entry:
        """
        차체(적재물 포함) footprint가 오염 영역에 들어가도 되는지 판단한다.

        영역을 모르면 UNKNOWN이며 호출자는 진입 금지로 처리한다.
        """
        if not isinstance(footprint, Box):
            return Entry.UNKNOWN
        zones = self.contamination(now_sec)
        if zones is None:
            return Entry.UNKNOWN
        return Entry.BLOCKED if any(footprint.intersects(zone) for zone in zones) \
            else Entry.ALLOWED
