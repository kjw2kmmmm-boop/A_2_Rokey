"""
유출 대응·복구 검증 모의 (순수 Python, ROS 비의존).

4단계 지시서(유출 대응 및 복구) 기준의 검증 전용 모형이다.

- 모의 오염 생성기(LeakSourceMock): 주입 중 A/B에서 seed로 가변 선택한
  하부 밸브 불완전 잠금을 흉내 낸다. 누출 원점은 선택된 작업장의 모의
  하부 밸브 좌표(MOCK_VALVE_XY_M) 근처에서만 정해져 CV 최근접 판정이
  같은 작업장을 가리킨다. 잠금 전에는 불규칙하게 오염이 퍼지고 잠금이
  확인되면 신규 파티클 발생을 즉시 멈춘다(기존 웅덩이는 유지되며
  누적 상태는 개수로만 노출한다). 생성기의 정답 좌표는 평가 기록
  (SimSpillTruth) 외에 나가지 않는다.
- 복구 상태 머신(LeakRecoveryMock): CV가 내는 감지(Detection)만 투입받아
  사건을 열고, 기존 SafetyMode·LeakPhase·LeakCause·ActionKind·SafetyAction
  어휘와 cleaning_plan/safety_policy/spill_tracker 논리를 재사용해 진행한다.
  사건 개설 시 양쪽 공급 차단과 양 로봇 정지를 요청하고, 정지 요청
  '수락(접수)'과 신선한 실제 정지 관측을 구분한다. 정상 배정은 사건이
  열린 동안 차단되고 안전 동작은 유지된다.
- 잠금 우선 게이트: 대상이 일치한 하부 잠금 결과(사건 ID 대조)와 최신
  잠금 상태가 확인되기 전에는 청소(START_CLEANING)를 만들지 않는다.
  누출 대응 중에는 배관을 자동 해체하지 않고 연결 상태를 유지한다.
  잠금 확인 뒤에도 사건 동안 공급 재개·로봇 움직임·관측 단절이 생기면
  청소로 넘어가지 않고 HOLD와 작업자 알림으로 끝낸다.
- 청소: 흡입→닦기 확인(report_clean_step) 뒤에만 CV 재확인 판정을 받는다.
  REMAIN은 1회만 재시도하고(총 2회, MAX_CLEAN_PASSES), UNKNOWN·단계 확인
  실패·재시도 소진·단계 기한 초과는 HOLD와 REQUEST_OPERATOR 알림으로
  끝낸다. 오래된·미래·타사건·대상 불일치 응답은 거부한다.
- 복구: 명시 승인(approve_recovery)과 살아 있는 현재 물리 관측(공급 정지,
  최신 배관 상태(연결 보존 허용), 유효한 현재 실제량, 위치, 포크)이
  확인되기 전에는 허용하지 않는다. 승인 뒤 차단 시점 실제량 기반 재주입
  계획(ResumePlan)을 돌려준다.

격리: 이 모듈은 기존 노드·코어·launch가 import하지 않는다(검증 시험 전용).
실제 밸브·로봇·시설을 움직이지 않고 ROS 의존이 없다. 이 모형의 통과를
실제 연동(ROS·Isaac·실물)의 성공 판정으로 써서는 안 된다. 시각은 모두
같은 가상 시계 기준 초, 양은 L, 거리는 m다.
"""

from dataclasses import dataclass
from math import hypot, isfinite
from random import Random
from typing import Mapping, Optional

from .cleaning_plan import to_clean_result
from .safety_policy import resume_plan, ResumePlan, RetryBudget
from .safety_supervisor import (
    ActionKind,
    CleanResult,
    LeakCause,
    LeakPhase,
    SafetyAction,
    SafetyMode,
)
from ..vision.spill_tracker import (
    AreaVerdict,
    Box,
    Detection,
    SimSpillTruth,
    SpillTracker,
)

# 4단계 기준: 최초 청소 + 잔여 시 재청소 1회. 기존 MAX_CLEANING_ATTEMPTS(3)와
# 별도의 4단계 모의 한도라 상수로 둔다.
MAX_CLEAN_PASSES = 2

# spill_tracker 영역 유효기간. 배포 설정(task_manager.yaml)과 같은 잠정값.
SPILL_REGION_MAX_AGE_SEC = 5.0

# 청소 한 패스의 단계 이름(흡입 → 닦기 → CV 재확인).
CLEAN_STEP_SUCTION = 'suction'
CLEAN_STEP_WIPE = 'wipe'

# begin_random_leak이 쓰는 모의 하부 밸브 좌표(m). 작업장 배치 근처 잠정값이며
# 실제 맵 좌표로 쓰지 않는다. 선택된 작업장 근처에서만 누출이 시작돼야
# CV 최근접 판정이 같은 작업장을 가리키기 때문이다.
MOCK_VALVE_XY_M = {'A': (10.4, 5.5), 'B': (10.4, 1.5)}


def _finite_sec(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not isfinite(value):
        raise ValueError(f'{label}은(는) 유한한 숫자여야 합니다: {value!r}')
    return float(value)


def _finite_stamp(value: object) -> bool:
    """검사 대상이 유한한 숫자 시각(불리언 제외)인지."""
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and isfinite(value))


# 작업장 관측 저장 모양: (시각 s, 공급 흐름, 배관 연결, 실제량 L, 연결 IBC).
_StationEntry = tuple[float, object, object, object, str]

# 작업장 좌표 매핑 입력 형태(begin_random_leak 선택 인자).
_XyMapping = Optional[Mapping[str, tuple[float, float]]]

# 청소 시도별 흡입·닦기 확인 시각 저장 모양: (흡입 s, 닦기 s).
_StepStamps = tuple[Optional[float], Optional[float]]


@dataclass
class _LeakTruth:
    """생성기 내부 참값. 좌표는 평가 기록 외에 노출하지 않는다."""

    station_id: str
    tank_id: str
    origin_xy_m: tuple[float, float]
    start_sec: float
    locked_sec: Optional[float] = None


@dataclass
class _Req:
    """내보낸 안전 동작 요청 기록."""

    action: SafetyAction
    sent_sec: float


class LeakSourceMock:
    """하부 밸브 불완전 잠금에 따른 오염 생성 모의. 복구 판단과 분리된다."""

    def __init__(
        self, seed: int = 0, camera_id: str = 'cctv_ne', frame_id: str = 'map',
        spread_m: float = 0.3, jitter_m: float = 0.15,
        event_period_sec: float = 1.0,
        verdicts: tuple[AreaVerdict, ...] = (
            AreaVerdict.REMAIN, AreaVerdict.CLEAN),
    ) -> None:
        """
        생성기를 만든다. 시각 단위는 초, 거리는 m이다.

        :param seed: A/B 선택·지터·불규칙 확산을 정하는 난수 seed.
        :param camera_id: 감지 보고에 붙는 카메라 이름.
        :param frame_id: 감지 영역 좌표계 이름.
        :param spread_m: 관측 영역 기본 크기.
        :param jitter_m: 관측 좌표에 섞는 지터 상한.
        :param event_period_sec: 확산 관측 최소 주기.
        :param verdicts: 청소 뒤 CV 재확인 판정 순서(기존 웅덩이 유지).
        """
        if not isinstance(camera_id, str) or not camera_id.strip():
            raise ValueError('camera_id는 비어 있지 않은 문자열이어야 합니다.')
        if not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError('frame_id는 비어 있지 않은 문자열이어야 합니다.')
        for name, value in (('spread_m', spread_m), ('jitter_m', jitter_m),
                            ('event_period_sec', event_period_sec)):
            if not isfinite(value) or value <= 0:
                raise ValueError(f'{name}은(는) 양의 유한값이어야 합니다.')
        if not verdicts or not all(
                isinstance(verdict, AreaVerdict) for verdict in verdicts):
            raise ValueError('verdicts는 AreaVerdict 한 개 이상이어야 합니다.')
        self._rng = Random(seed)
        self.camera_id = camera_id
        self.frame_id = frame_id
        self._spread_m = float(spread_m)
        self._jitter_m = float(jitter_m)
        self._event_period_sec = float(event_period_sec)
        self._verdicts = tuple(verdicts)
        self._leak: Optional[_LeakTruth] = None
        self._last_emit_sec: Optional[float] = None
        self._next_event = 1
        # 누적 웅덩이(내부 상태). 잠금 뒤에는 더하지 않고, 좌표는 노출하지 않는다.
        self._puddles: list[Box] = []

    # ---- 누출 시작 ------------------------------------------------------------
    @property
    def leak_started(self) -> bool:
        """누출이 시작됐는지. 하자 시험에서만 쓴다."""
        return self._leak is not None

    @property
    def leaking_tank_id(self) -> Optional[str]:
        """누출 중인 IBC ID. 하자(세계 시뮬레이터) 연결용이며 판단에 쓰지 않는다."""
        return self._leak.tank_id if self._leak is not None else None

    @property
    def valve_locked(self) -> bool:
        """하부 밸브 잠금 보고를 받았는지. 새 발생은 이미 멈춘 상태다."""
        return self._leak is not None and self._leak.locked_sec is not None

    @property
    def puddle_count(self) -> int:
        """누적 웅덩이 개수. 잠금 뒤에도 유지되는지 확인용이며 좌표는 노출하지 않는다."""
        return len(self._puddles)

    def begin_leak(
        self, station_id: str, tank_id: str,
        origin_xy_m: tuple[float, float], now_sec: float,
    ) -> SimSpillTruth:
        """
        누출을 시작하고 평가 기록용 참값을 반환한다.

        참값 좌표는 반환값(평가 기록 전용)과 생성기 내부에만 있으며, 복구
        상태 머신에 전달되는 관측(Detection)에는 지터가 섞인다.
        """
        if not isinstance(station_id, str) or not station_id.strip():
            raise ValueError('station_id는 비어 있지 않은 문자열이어야 합니다.')
        if not isinstance(tank_id, str) or not tank_id.strip():
            raise ValueError('tank_id는 비어 있지 않은 문자열이어야 합니다.')
        for value in (*origin_xy_m, now_sec):
            _finite_sec(value, '누출 시작 값')
        self._leak = _LeakTruth(station_id, tank_id, tuple(origin_xy_m),
                                float(now_sec))
        self._last_emit_sec = None
        self._puddles = []
        return SimSpillTruth('Medium', tuple(origin_xy_m), float(now_sec),
                             tank_id=tank_id)

    def begin_random_leak(
        self, filling_station_ids: tuple[str, ...],
        tank_by_station: Mapping[str, str], now_sec: float,
        valve_xy_by_station: _XyMapping = None,
    ) -> tuple[str, str]:
        """
        주입 중인 작업장 중 하나를 seed로 골라 누출을 시작한다.

        원점은 선택된 작업장의 모의 하부 밸브 좌표 근처에서 만든다. 두
        작업장 어디서든 같은 확률로 원점을 뿌리면 CV 최근접 판정이 선택되지
        않은 쪽을 가리킬 수 있어서다. 좌표는 잠정 모의값이며 실제 맵으로
        쓰지 않는다.
        """
        valve_xy = dict(MOCK_VALVE_XY_M)
        if valve_xy_by_station is not None:
            valve_xy.update(valve_xy_by_station)
        filling = tuple(station_id for station_id in filling_station_ids
                        if tank_by_station.get(station_id))
        if not filling:
            raise ValueError('주입 중인 작업장이 없어 누출을 시작할 수 없습니다.')
        station_id = self._rng.choice(filling)
        tank_id = tank_by_station[station_id]
        if station_id not in valve_xy:
            raise ValueError(f'모의 하부 밸브 좌표가 없습니다: {station_id}')
        base_x, base_y = valve_xy[station_id]
        jitter = self._jitter_m
        origin = (base_x + self._rng.uniform(-jitter, jitter),
                  base_y + self._rng.uniform(-jitter, jitter))
        self.begin_leak(station_id, tank_id, origin, now_sec)
        return station_id, tank_id

    # ---- 관측 생성 ------------------------------------------------------------
    def emit_detections(self, now_sec: float) -> tuple[Detection, ...]:
        """
        확산 관측 한 주기分을 만든다. 잠금 뒤에는 신규 발생을 멈춘다().

        불규칙함은 주기 최소 간격과 난수 건너뛰기로 표현한다. 관측 영역은
        참값 원점에 지터를 섞은 사각형이라 정답 좌표 그대로가 아니다.
        """
        now_sec = _finite_sec(now_sec, 'now_sec')
        leak = self._leak
        if leak is None or leak.locked_sec is not None:
            return ()
        if (self._last_emit_sec is not None
                and now_sec - self._last_emit_sec < self._event_period_sec):
            return ()
        self._last_emit_sec = now_sec
        if self._rng.random() < 0.25:
            return ()
        jitter = self._jitter_m
        center_x = leak.origin_xy_m[0] + self._rng.uniform(-jitter, jitter)
        center_y = leak.origin_xy_m[1] + self._rng.uniform(-jitter, jitter)
        half = self._spread_m / 2 + self._rng.uniform(0.0, jitter / 2)
        region = Box(center_x - half, center_y - half,
                     center_x + half, center_y + half)
        # 누적 오염 상태: 잠금 뒤에는 더하지 않는다. 좌표는 노출하지 않는다.
        self._puddles.append(region)
        event_id = f'mock-leak-{self._next_event}'
        self._next_event += 1
        return (Detection(event_id, self.camera_id, '', self.frame_id,
                          now_sec, (region,)),)

    def report_valve_locked(self, tank_id: str, now_sec: float) -> bool:
        """
        하부 밸브 잠금 보고. 대상이 누출 중인 IBC와 같으면 새 발생을 멈춘다.

        기존 웅덩이는 그대로 둔다(청소와 CV 재확인이 처리한다).
        """
        leak = self._leak
        if leak is None or tank_id != leak.tank_id:
            return False
        leak.locked_sec = _finite_sec(now_sec, 'now_sec')
        return True

    def cv_verdict(self, attempt: int) -> AreaVerdict:
        """청소 `attempt`회차 뒤 CV 재확인 판정(1부터, 시퀀스 끝은 반복)."""
        if isinstance(attempt, bool) or not isinstance(attempt, int) \
                or attempt < 1:
            raise ValueError('청소 시도 번호는 1 이상의 정수여야 합니다.')
        return self._verdicts[min(attempt, len(self._verdicts)) - 1]


class LeakRecoveryMock:
    """CV 감지만으로 유출 대응·복구를 진행하는 검증용 상태 머신."""

    def __init__(
        self, run_id: str = 'mock-leak-run',
        station_ids: tuple[str, ...] = ('A', 'B'),
        robot_ids: tuple[str, ...] = ('lift', 'master'),
        forklift_id: str = 'lift',
        station_xy_m: Optional[Mapping[str, tuple[float, float]]] = None,
        target_fill_l: float = 900.0, fill_rate_lps: float = 10.0,
        observation_max_age_sec: float = 2.0,
        future_tolerance_sec: float = 0.5, phase_timeout_sec: float = 30.0,
        cleaning_timeout_sec: float = 180.0, frame_id: str = 'map',
    ) -> None:
        """
        모형을 만든다. 시각은 초, 양은 L, 거리는 m이다.

        :param station_ids: 감시하는 작업장(양쪽 공급 차단 대상).
        :param robot_ids: 정지를 요청하는 로봇(양 로봇).
        :param forklift_id: 포크 하강을 확인할 지게차 robot_ids 원소.
        :param station_xy_m: 잠금 대상 선택에 쓰는 작업장 좌표. None이면
            배치 기준값 A(10.4, 6.0), B(10.4, 1.0)을 쓴다.
        :param observation_max_age_sec: 관측·확인 신호 유효 기간.
        :param future_tolerance_sec: 이보다 앞선(미래) 관측 시각 허용 차.
        :param phase_timeout_sec: 단계별 기한(청소는 별도).
        :param cleaning_timeout_sec: 청소 한 패스의 기한.
        """
        if station_xy_m is None:
            station_xy_m = {'A': (10.4, 6.0), 'B': (10.4, 1.0)}
        if not station_ids or len(set(station_ids)) != len(station_ids):
            raise ValueError('station_ids는 비지 않은 고유 목록이어야 합니다.')
        if forklift_id not in robot_ids:
            raise ValueError('forklift_id는 robot_ids 안에 있어야 합니다.')
        for seconds in (observation_max_age_sec, future_tolerance_sec,
                        phase_timeout_sec, cleaning_timeout_sec):
            if not isfinite(seconds) or seconds <= 0:
                raise ValueError('기한·허용차는 양의 유한값이어야 합니다.')
        for station_id in station_ids:
            if station_id not in station_xy_m:
                raise ValueError(f'작업장 좌표가 없습니다: {station_id}')
        self.tracker = SpillTracker(run_id, frame_id, SPILL_REGION_MAX_AGE_SEC,
                                    future_tolerance_sec=future_tolerance_sec)
        self.station_ids = tuple(station_ids)
        self.robot_ids = tuple(robot_ids)
        self.forklift_id = forklift_id
        self._station_xy_m = dict(station_xy_m)
        self._target_fill_l = float(target_fill_l)
        self._fill_rate_lps = float(fill_rate_lps)
        self._max_age_sec = float(observation_max_age_sec)
        self._future_tol_sec = float(future_tolerance_sec)
        self._phase_timeout_sec = float(phase_timeout_sec)
        self._cleaning_timeout_sec = float(cleaning_timeout_sec)
        self.run_id = run_id
        self.mode = SafetyMode.CLEAR
        self.leak_phase: Optional[LeakPhase] = None
        self.incident_id: Optional[str] = None
        self.cause: Optional[LeakCause] = None
        self.events: list[str] = []
        self.resume_plans: tuple[ResumePlan, ...] = ()
        self._epoch = 0
        self._phase_deadline_sec: Optional[float] = None
        self._requests: dict[tuple[ActionKind, str], _Req] = {}
        self._pending: list[SafetyAction] = []
        # (시각, 공급 흐름, 배관 연결, 실제량 L, 연결 IBC) 순서로 저장한다.
        self._stations: dict[str, _StationEntry] = {}
        self._robots: dict[str, tuple[float, object, object]] = {}
        self._valves: dict[str, tuple[float, Optional[bool]]] = {}
        self._tank_locations: dict[str, tuple[float, str]] = {}
        self._stop_ack_sec: dict[str, float] = {}
        self._connected_tanks: dict[str, str] = {}
        self._volume_at_cutoff_l: dict[str, float] = {}
        self._lock_target: Optional[str] = None
        self._lock_result: Optional[tuple[str, bool, float]] = None
        self._cleaning = RetryBudget(MAX_CLEAN_PASSES)
        self._cleaning_attempt = 0
        # 시도별 흡입·닦기 확인 시각: attempt -> (흡입 s, 닦기 s).
        self._clean_steps: dict[int, _StepStamps] = {}
        # 마지막으로 받은 구동 호출(tick·보고)의 시각. 관측 조기 거부 기준.
        self._now_sec: Optional[float] = None

    # ---- 관측 입력 ------------------------------------------------------------
    def _stamp_ok(self, stamp_sec: object, now_sec: float) -> bool:
        """관측 시각이 유효 창(오래됨·미래 아님) 안에 있는지."""
        if not _finite_stamp(stamp_sec):
            return False
        if stamp_sec > now_sec + self._future_tol_sec:
            return False
        return now_sec - stamp_sec <= self._max_age_sec

    def _observe_stamp_ok(self, stamp_sec: object) -> bool:
        """
        관측 저장 전 조기 검증. 미래 시각은 다음 구동 호출과 함께 본다.

        마지막 구동 호출보다 유효 기간 이상 오래된 관측만 여기서 거부하고,
        정밀한 신선도(요청 뒤 관측인지 포함)는 사용 시점에 판정한다.
        """
        if not _finite_stamp(stamp_sec):
            return False
        if self._now_sec is not None and \
                self._now_sec - float(stamp_sec) > self._max_age_sec:
            return False
        return True

    def observe_station(
        self, station_id: str, stamp_sec: float,
        supply_flowing: Optional[bool], pipe_connected: Optional[bool],
        volume_l: Optional[float], tank_id: str,
    ) -> bool:
        """작업장 실제 상태 관측. 명백히 오래된·잘못된 시각이면 거부한다."""
        if station_id not in self.station_ids:
            return False
        if volume_l is not None:
            _finite_sec(volume_l, 'volume_l')
        if not self._observe_stamp_ok(stamp_sec):
            return False
        self._stations[station_id] = (float(stamp_sec), supply_flowing,
                                      pipe_connected, volume_l, tank_id or '')
        return True

    def observe_robot(
        self, robot_id: str, stamp_sec: float, stopped: Optional[bool],
        forks_raised: Optional[bool] = None,
    ) -> bool:
        """로봇 실제 상태 관측. 명백히 오래된·잘못된 시각이면 거부한다."""
        if robot_id not in self.robot_ids:
            return False
        if not self._observe_stamp_ok(stamp_sec):
            return False
        self._robots[robot_id] = (float(stamp_sec), stopped, forks_raised)
        return True

    def observe_valve(
        self, tank_id: str, stamp_sec: float, locked: Optional[bool],
    ) -> bool:
        """IBC 하부 밸브 실제 상태 관측. 명백히 오래된·잘못된 시각이면 거부한다."""
        if not isinstance(tank_id, str) or not tank_id.strip():
            return False
        if not self._observe_stamp_ok(stamp_sec):
            return False
        self._valves[tank_id] = (float(stamp_sec), locked)
        return True

    def observe_tank(
        self, tank_id: str, stamp_sec: float, location: str,
    ) -> bool:
        """IBC 실제 위치 관측(복구 승인의 위치 신선도 확인용)."""
        if not isinstance(tank_id, str) or not tank_id.strip():
            return False
        if not self._observe_stamp_ok(stamp_sec):
            return False
        self._tank_locations[tank_id] = (float(stamp_sec), location)
        return True

    def ack_robot_stop(self, robot_id: str, now_sec: float) -> None:
        """정지·취소 요청의 '수락(접수)'만 기록한다. 실제 정지는 관측으로 확인한다."""
        if robot_id not in self.robot_ids:
            return
        now_sec = _finite_sec(now_sec, 'now_sec')
        self._now_sec = now_sec
        self._stop_ack_sec[robot_id] = _finite_sec(now_sec, 'now_sec')
        self.events.append(
            f'[robot={robot_id}] 정지 요청 수락(접수) at {now_sec:.3f}s. '
            '실제 정지는 관측으로 확인한다')

    # ---- 사건 입력 ------------------------------------------------------------
    def report_detection(
        self, detection: Detection, now_sec: float,
    ) -> tuple[bool, str]:
        """CV 감지 한 건. 새 사건이면 양쪽 차단·양 로봇 정지를 요청한다."""
        now_sec = _finite_sec(now_sec, 'now_sec')
        self._now_sec = now_sec
        if self.mode != SafetyMode.CLEAR:
            return False, f'대응 중({self.mode.name})이라 새 사건을 열지 않습니다.'
        result = self.tracker.report_detection(detection, now_sec)
        if not result.accepted:
            return False, result.reason
        if not result.is_new:
            return True, result.reason
        self.incident_id = result.incident_id
        self.cause = LeakCause.IBC_VALVE
        self.mode = SafetyMode.LEAK_RESPONSE
        self._epoch += 1
        self._requests.clear()
        self._connected_tanks = {}
        self._volume_at_cutoff_l = {}
        self._lock_target = None
        self._lock_result = None
        self._clean_steps = {}
        for station_id in self.station_ids:
            entry = self._stations.get(station_id)
            if entry is not None and entry[2] is True and entry[4]:
                self._connected_tanks[station_id] = entry[4]
            if entry is not None and entry[3] is not None:
                self._volume_at_cutoff_l[station_id] = float(entry[3])
        self._enter_phase(LeakPhase.ISOLATING, now_sec)
        for station_id in self.station_ids:
            self._pending.append(self._request(
                ActionKind.CUTOFF_SUPPLY, station_id, now_sec,
                '유출 감지, 양쪽 공급 차단'))
        for robot_id in self.robot_ids:
            self._pending.append(self._request(
                ActionKind.SAFE_STOP_ROBOT, robot_id, now_sec,
                '유출 감지, 정상 업무 중단 요청'))
        self.events.append(
            f'[incident={self.incident_id}] 유출 감지로 대응 시작. '
            f'연결 IBC={sorted(self._connected_tanks.values())}')
        return True, f'사건 개설: {self.incident_id}'

    # ---- 잠금·청소 결과 입력 ---------------------------------------------------
    def report_valve_result(
        self, incident_id: str, tank_id: str, locked: bool, now_sec: float,
    ) -> bool:
        """
        하부 잠금 결과. 사건 ID와 요청한 대상이 아니면 거부한다.

        같은 IBC의 이전 사건 응답이 성공으로 처리되지 않게 입력에서 사건
        ID를 대조한다. 잠금 확인은 결과와 최신 밸브 상태 관측(observe_valve)
        을 함께 봐야 완료로 본다.
        """
        now_sec = _finite_sec(now_sec, 'now_sec')
        self._now_sec = now_sec
        if incident_id != self.incident_id:
            self.events.append(
                f'[tank={tank_id}] 잠금 결과 사건 불일치({incident_id}), 거부')
            return False
        request = self._requests.get((ActionKind.CLOSE_IBC_VALVE, tank_id))
        if (request is None or self._lock_target != tank_id
                or now_sec <= request.sent_sec or type(locked) is not bool
                or self.mode != SafetyMode.LEAK_RESPONSE
                or (self._lock_result is not None
                    and now_sec <= self._lock_result[2])):
            self.events.append(
                f'[tank={tank_id}] 잠금 결과 대상 불일치, 거부 at {now_sec:.3f}s')
            return False
        self._lock_result = (tank_id, locked, now_sec)
        self.events.append(
            f'[tank={tank_id}] 하부 잠금 결과 {locked} at {now_sec:.3f}s')
        return True

    def report_clean_step(
        self, incident_id: str, attempt: int, step: str, success: bool,
        stamp_sec: float, now_sec: float,
    ) -> tuple[bool, str]:
        """
        흡입·닦기 단계 확인. 현재 사건·시도의 새 시각만 받는다.

        순서는 흡입 뒤 닦기다. 각 단계는 이전 단계보다 새 관측 시각이어야
        하고, 실패(success=False) 확인은 곧바로 HOLD와 작업자 알림으로
        끝낸다. 두 단계가 모두 확인되기 전에는 CV 판정을 받지 않는다.
        """
        now_sec = _finite_sec(now_sec, 'now_sec')
        self._now_sec = now_sec
        if incident_id != self.incident_id or \
                self.leak_phase != LeakPhase.CLEANING:
            return False, '현재 사건의 청소 단계가 아닙니다.'
        if attempt != self._cleaning_attempt:
            return False, f'청소 시도 번호가 다릅니다: {attempt}'
        if not self.cleaning_allowed(now_sec):
            return False, '청소 승인 조건이 유지되지 않았습니다.'
        if step not in (CLEAN_STEP_SUCTION, CLEAN_STEP_WIPE):
            return False, f'알 수 없는 청소 단계: {step}'
        if not self._stamp_ok(stamp_sec, now_sec):
            return False, '오래되거나 미래 시각의 단계 확인 응답입니다.'
        attempt_start = self._phase_deadline_sec - self._cleaning_timeout_sec
        if stamp_sec <= attempt_start:
            return False, '청소 요청 이후의 단계 확인이 필요합니다.'
        done = self._clean_steps.get(attempt, (None, None))
        if step == CLEAN_STEP_WIPE and done[0] is None:
            return False, '흡입 확인이 먼저여야 합니다.'
        latest = done[1] if done[1] is not None else done[0]
        if latest is not None and stamp_sec <= latest:
            return False, '단계 확인 시각이 이전 확인보다 새것이 아닙니다.'
        if success is not True:
            self._clean_steps.pop(attempt, None)
            self._hold(now_sec, f'[incident={incident_id}][attempt={attempt}] '
                                f'{step} 확인 실패')
            return True, f'{step} 확인 실패, HOLD와 작업자 알림으로 전환'
        if step == CLEAN_STEP_SUCTION:
            self._clean_steps[attempt] = (float(stamp_sec), done[1])
        else:
            self._clean_steps[attempt] = (done[0], float(stamp_sec))
        self.events.append(
            f'[incident={incident_id}][attempt={attempt}] {step} 확인 '
            f'at {stamp_sec:.3f}s')
        return True, f'{step} 확인 반영'

    def report_clean_verdict(
        self, incident_id: str, attempt: int, verdict: AreaVerdict,
        stamp_sec: float, now_sec: float, remaining: tuple[Box, ...] = (),
    ) -> tuple[bool, str]:
        """
        청소 뒤 CV 재확인 판정. 현재 사건·시도·신선한 관측만 받는다.

        CLEAN이면 복구 대기(RECOVERING), REMAIN은 1회만 재시도하고,
        UNKNOWN·재시도 소진은 HOLD와 작업자 알림으로 끝낸다.
        """
        now_sec = _finite_sec(now_sec, 'now_sec')
        self._now_sec = now_sec
        if incident_id != self.incident_id or \
                self.leak_phase != LeakPhase.CLEANING:
            return False, '현재 사건의 청소 단계가 아닙니다.'
        if attempt != self._cleaning_attempt:
            return False, f'청소 시도 번호가 다릅니다: {attempt}'
        if not self.cleaning_allowed(now_sec):
            return False, '청소 승인 조건이 유지되지 않았습니다.'
        if not self._stamp_ok(stamp_sec, now_sec):
            return False, '오래되거나 미래 시각의 재확인 응답입니다.'
        steps = self._clean_steps.get(attempt, (None, None))
        if steps[0] is None or steps[1] is None:
            return False, '흡입·닦기 확인이 끝나지 않아 판정을 받지 않습니다.'
        if stamp_sec <= max(steps):
            return False, '재확인 시각이 단계 확인보다 새것이 아닙니다.'
        if not self.tracker.verify_area(
                incident_id, self.tracker.frame_id, stamp_sec, verdict,
                now_sec, remaining):
            return False, '추적기가 재확인을 받아들이지 않았습니다.'
        result = to_clean_result(verdict)
        if result == CleanResult.CLEAN:
            self.leak_phase = LeakPhase.DONE
            self.mode = SafetyMode.RECOVERING
            self.events.append(f'[incident={incident_id}] 청결 확인')
            return True, '청결 확인, 복구 대기 상태로 전환'
        if result == CleanResult.UNKNOWN:
            self._hold(now_sec, f'[incident={incident_id}] 청소 판정 불가'
                                '(UNKNOWN)')
            return True, '판정 불가(UNKNOWN), HOLD와 작업자 알림으로 전환'
        retry = self._cleaning.try_next()
        if retry is None:
            self._hold(now_sec, f'[incident={incident_id}] 청소 '
                                f'{MAX_CLEAN_PASSES}회 실패')
            return True, '최종 실패, HOLD와 작업자 알림으로 전환'
        self._cleaning_attempt = retry
        self._phase_deadline_sec = now_sec + self._cleaning_timeout_sec
        self._pending.append(self._action(
            ActionKind.START_CLEANING, 'spill', retry, f'청소 {retry}회차'))
        self.events.append(f'[incident={incident_id}] 잔여 오염, {retry}회차 재청소')
        return True, f'잔여 오염, {retry}회차 재청소(최대 {MAX_CLEAN_PASSES}회)'

    # ---- 승인 ----------------------------------------------------------------
    def approve_recovery(
        self, now_sec: float, approved: bool,
    ) -> tuple[bool, str]:
        """
        명시 복구 승인. 신선한 실제 상태가 확인되기 전에는 허용하지 않는다.

        승인되면 차단 시점 실제량 기반 재주입 계획을 만들고 사건을 닫아
        정상 업무를 허용한다. 거부 사유는 recovery_blocker()에 있다.
        """
        now_sec = _finite_sec(now_sec, 'now_sec')
        self._now_sec = now_sec
        blocker = self.recovery_blocker(now_sec)
        if approved is not True or blocker:
            return False, blocker or '승인이 거부됐습니다.'
        incident_id = self.incident_id
        plans = tuple(
            resume_plan(
                station_id,
                min(self._stations[station_id][3], self._target_fill_l),
                self._target_fill_l, self._fill_rate_lps)
            for station_id in sorted(self._connected_tanks))
        self.resume_plans = plans
        self.tracker.close_incident(incident_id)
        self.mode = SafetyMode.CLEAR
        self.incident_id = None
        self.cause = None
        self.leak_phase = None
        self.events.append(f'[incident={incident_id}] 복구 승인, 정상 업무 재개')
        return True, '복구를 승인했습니다. 잔량 계획을 resume_plans에 두었습니다.'

    # ---- 판정 전용 조회 --------------------------------------------------------
    def normal_command_allowed(self, now_sec: float) -> bool:
        """정상 업무 명령을 내보내도 되는지. 사건이 열린 동안 거짓이다."""
        del now_sec
        return self.mode == SafetyMode.CLEAR

    def cleaning_allowed(self, now_sec: float) -> bool:
        """모의 청소가 가능한지. HOLD·기한 초과 뒤에는 거짓이다."""
        return (self._response_ready(now_sec)
                and self.leak_phase == LeakPhase.CLEANING)

    def _response_ready(self, now_sec: float) -> bool:
        return (self.mode == SafetyMode.LEAK_RESPONSE
                and self._phase_deadline_sec is not None
                and now_sec < self._phase_deadline_sec
                and self._lock_confirmed(now_sec)
                and self._isolation_broken(now_sec) is None)

    def recovery_blocker(self, now_sec: float) -> Optional[str]:
        """복구 승인을 막는 이유. 승인 가능하면 None."""
        now_sec = _finite_sec(now_sec, 'now_sec')
        if self.mode != SafetyMode.RECOVERING:
            return '복구 대기 상태가 아님'
        if not self.tracker.is_clean(self.incident_id):
            return '추적기 청결 미확인'
        if not self._lock_confirmed(now_sec):
            return '하부 잠금 결과·최신 상태 미확인'
        for station_id in self.station_ids:
            if station_id not in self._stations:
                return f'[station={station_id}] 관측 없음'
            stamp, supply, pipe, volume, _ = self._stations[station_id]
            if not self._stamp_ok(stamp, now_sec):
                return f'[station={station_id}] 관측 단절'
            if supply is not False:
                return f'[station={station_id}] 공급 정지 미확인'
            if pipe is None:
                # 최신 배관 상태는 알 수 있어야 한다(연결 보존은 허용).
                return f'[station={station_id}] 배관 상태 미확인'
            if station_id in self._connected_tanks and (
                    volume is None or not isfinite(volume) or volume < 0):
                # 복구 판정은 살아 있는 현재 실제량 관측을 근거로 한다.
                return f'[station={station_id}] 현재 실제량 미확인'
        for robot_id in self.robot_ids:
            entry = self._robots.get(robot_id)
            if entry is None or not self._stamp_ok(entry[0], now_sec):
                return f'[robot={robot_id}] 관측 단절'
            if entry[1] is not True:
                return f'[robot={robot_id}] 정지 미확인'
        forks = self._robots.get(self.forklift_id)
        if forks is None or forks[2] is not False:
            return '포크 하강 미확인'
        for station_id, tank_id in self._connected_tanks.items():
            location = self._tank_locations.get(tank_id)
            if location is None or not self._stamp_ok(location[0], now_sec):
                return f'[tank={tank_id}] 위치 관측 단절'
            if location[1] != station_id:
                return f'[tank={tank_id}] 원래 작업장 위치 미확인'
        for station_id in self._connected_tanks:
            volume = self._volume_at_cutoff_l.get(station_id)
            if volume is None or not isfinite(volume) or volume < 0:
                return f'[station={station_id}] 차단 시점 실제량 미확인'
        return None

    # ---- 주기 처리 ------------------------------------------------------------
    def tick(self, now_sec: float) -> tuple[SafetyAction, ...]:
        """
        대기 중 안전 동작을 내보내고 단계를 진행·기한 확인한다.

        진행 중 생긴 HOLD 요청(정지·차단·작업자 알림)도 같은 tick에 나가도록
        끝에서 한 번 더 대기열을 합친다.
        """
        now_sec = _finite_sec(now_sec, 'now_sec')
        self._now_sec = now_sec
        actions = self._pending
        self._pending = []
        if self.mode != SafetyMode.LEAK_RESPONSE:
            return tuple(actions)
        deadline = self._phase_deadline_sec
        if deadline is not None and now_sec >= deadline:
            self._hold(now_sec, f'[incident={self.incident_id}] 단계 기한 초과')
        elif self.leak_phase == LeakPhase.ISOLATING:
            actions += self._progress_isolation(now_sec)
        elif self.leak_phase == LeakPhase.INSPECT_SOURCE:
            actions += self._progress_inspection(now_sec)
        elif (self.leak_phase == LeakPhase.CLEANING
                and not self.cleaning_allowed(now_sec)):
            self._hold(now_sec, f'[incident={self.incident_id}] 청소 중 격리 확인 실패')
        if self.mode == SafetyMode.HOLD:
            actions = [action for action in actions
                       if action.kind != ActionKind.START_CLEANING]
        actions += self._pending
        self._pending = []
        return tuple(actions)

    # ---- 내부: 전이·요청 -------------------------------------------------------
    def _hold(self, now_sec: float, reason: str) -> None:
        """HOLD로 가며 안전 정지·차단·작업자 알림을 요청한다."""
        if self.mode == SafetyMode.HOLD:
            return
        self.mode = SafetyMode.HOLD
        self.leak_phase = None
        self._epoch += 1
        self._pending = [action for action in self._pending
                         if action.kind != ActionKind.START_CLEANING]
        for robot_id in self.robot_ids:
            self._pending.append(self._request(
                ActionKind.SAFE_STOP_ROBOT, robot_id, now_sec, reason))
        for station_id in self.station_ids:
            self._pending.append(self._request(
                ActionKind.CUTOFF_SUPPLY, station_id, now_sec, reason))
        self._pending.append(self._action(
            ActionKind.REQUEST_OPERATOR, 'operator', 1, reason))
        self.events.append(f'HOLD: {reason}. 작업자 확인 필요')

    def _action(
        self, kind: ActionKind, target: str, attempt: int, reason: str,
    ) -> SafetyAction:
        scope = self.incident_id or 'system'
        return SafetyAction(
            f'{self.run_id}/{scope}/e{self._epoch}/{kind.name.lower()}'
            f'/{target}/a{attempt}', kind, target, reason)

    def _request(
        self, kind: ActionKind, target: str, now_sec: float, reason: str,
    ) -> SafetyAction:
        action = self._action(kind, target, 1, reason)
        self._requests[(kind, target)] = _Req(action, now_sec)
        return action

    def _enter_phase(self, phase: LeakPhase, now_sec: float) -> None:
        timeout = (self._cleaning_timeout_sec if phase == LeakPhase.CLEANING
                   else self._phase_timeout_sec)
        self.leak_phase = phase
        self._phase_deadline_sec = now_sec + timeout

    def _confirmed_after(
        self, kind: ActionKind, target: str, now_sec: float,
        stamp: Optional[float], confirmed: bool,
    ) -> bool:
        """요청 뒤에 온 신선한 관측만 완료로 본다(접수와 구분)."""
        request = self._requests.get((kind, target))
        if request is None or stamp is None:
            return False
        if not self._stamp_ok(stamp, now_sec) or stamp <= request.sent_sec:
            return False
        return confirmed

    def _progress_isolation(self, now_sec: float) -> list[SafetyAction]:
        """공급 차단·실제 정지·포크 하강을 관측으로 확인한다."""
        actions: list[SafetyAction] = []
        for station_id in self.station_ids:
            entry = self._stations.get(station_id)
            cut = entry is not None and self._confirmed_after(
                ActionKind.CUTOFF_SUPPLY, station_id, now_sec,
                entry[0], entry[1] is False)
            if not cut:
                return actions
        for robot_id in self.robot_ids:
            entry = self._robots.get(robot_id)
            stopped = entry is not None and self._confirmed_after(
                ActionKind.SAFE_STOP_ROBOT, robot_id, now_sec,
                entry[0], entry[1] is True)
            if not stopped:
                return actions
        forks = self._robots.get(self.forklift_id)
        forks_down = forks is not None and self._stamp_ok(forks[0], now_sec) \
            and forks[2] is False
        if not forks_down:
            fork_requested = (
                (ActionKind.LOWER_FORKS, self.forklift_id) in self._requests)
            forks_fresh = False
            if forks is not None:
                forks_fresh = self._stamp_ok(forks[0], now_sec)
            if not fork_requested and forks_fresh:
                actions.append(self._request(
                    ActionKind.LOWER_FORKS, self.forklift_id, now_sec,
                    '지게차 정지 확인, 포크 안전 하강'))
            return actions
        self._enter_phase(LeakPhase.INSPECT_SOURCE, now_sec)
        self.events.append(
            f'[incident={self.incident_id}] 차단·정지·포크 확인, 잠금 대상 확인')
        return actions

    def _progress_inspection(self, now_sec: float) -> list[SafetyAction]:
        """대상 잠금과 격리 유지를 확인한 뒤 청소로 넘어간다(자동 해체 없음)."""
        actions: list[SafetyAction] = []
        if self._lock_target is None:
            self._lock_target = self._choose_lock_target()
            if self._lock_target is None:
                self._hold(now_sec, f'[incident={self.incident_id}] '
                                    '잠금 대상을 정할 수 없음')
                return actions
            actions.append(self._request(
                ActionKind.CLOSE_IBC_VALVE, self._lock_target, now_sec,
                '누출 근처 연결 IBC 하부 잠금'))
            self.events.append(
                f'[incident={self.incident_id}][tank={self._lock_target}] '
                '하부 잠금 요청')
            return actions
        if not self._lock_confirmed(now_sec):
            result = self._lock_result
            if result is not None and result[1] is not True:
                self._hold(now_sec, f'[tank={self._lock_target}] '
                                    '하부 잠금 실패 보고')
            return actions
        broken = self._isolation_broken(now_sec)
        if broken is not None:
            # 사건 동안 공급 재개·로봇 움직임·관측 단절이면 청소로 넘어가지
            # 않는다(안전 쪽). 배관은 자동 해체하지 않고 연결을 유지한다.
            self._hold(now_sec, f'[incident={self.incident_id}] '
                                f'격리 유지 실패: {broken}')
            return actions
        attempt = self._cleaning.try_next()
        if attempt is None:
            self._hold(now_sec, f'[incident={self.incident_id}] '
                                f'청소 {MAX_CLEAN_PASSES}회 실패')
            return actions
        self._cleaning_attempt = attempt
        self._enter_phase(LeakPhase.CLEANING, now_sec)
        actions.append(self._action(
            ActionKind.START_CLEANING, 'spill', attempt, f'청소 {attempt}회차'))
        self.events.append(
            f'[incident={self.incident_id}] 잠금 확인(배관 연결 유지), '
            f'청소 {attempt}회차')
        return actions

    def _choose_lock_target(self) -> Optional[str]:
        """관측 영역과 가장 가까운 연결 IBC를 잠금 대상으로 고른다."""
        regions = self.tracker.inspection_regions(self.incident_id)
        if not regions or not self._connected_tanks:
            return None
        center_x = sum((box.x_min_m + box.x_max_m) for box in regions) \
            / (2 * len(regions))
        center_y = sum((box.y_min_m + box.y_max_m) for box in regions) \
            / (2 * len(regions))
        candidates = []
        for station_id, tank_id in self._connected_tanks.items():
            x_m, y_m = self._station_xy_m[station_id]
            distance = hypot(x_m - center_x, y_m - center_y)
            candidates.append((distance, tank_id))
        return min(candidates)[1]

    def _lock_confirmed(self, now_sec: float) -> bool:
        """대상 일치 잠금 결과와 최신 잠금 상태가 함께 확인됐는지."""
        target = self._lock_target
        request = self._requests.get((ActionKind.CLOSE_IBC_VALVE, target)) \
            if target else None
        result = self._lock_result
        valve = self._valves.get(target) if target else None
        if request is None or result is None or valve is None:
            return False
        if result[0] != target or result[1] is not True:
            return False
        if not self._stamp_ok(valve[0], now_sec):
            return False
        return valve[1] is True and valve[0] > request.sent_sec

    def _isolation_broken(self, now_sec: float) -> Optional[str]:
        """
        잠금 확인 뒤 청소로 넘어가기 전 격리 유지를 본다.

        사건 동안 공급이 다시 흐르거나 로봇이 움직였거나 관측이 단절되면
        그 이유를 반환한다. 배관은 자동 해체하지 않으므로 연결 상태는
        문제 삼지 않는다. 유지되고 있으면 None이다.
        """
        for station_id in self.station_ids:
            entry = self._stations.get(station_id)
            if entry is None or not self._stamp_ok(entry[0], now_sec):
                return f'[station={station_id}] 관측 단절'
            if entry[1] is not False:
                return f'[station={station_id}] 공급이 다시 흐름'
        for robot_id in self.robot_ids:
            entry = self._robots.get(robot_id)
            if entry is None or not self._stamp_ok(entry[0], now_sec):
                return f'[robot={robot_id}] 관측 단절'
            if entry[1] is not True:
                return f'[robot={robot_id}] 정지가 풀림'
        if self._robots[self.forklift_id][2] is not False:
            return '포크 하강 상태 미확인'
        return None


__all__ = [
    'CLEAN_STEP_SUCTION',
    'CLEAN_STEP_WIPE',
    'LeakRecoveryMock',
    'LeakSourceMock',
    'MAX_CLEAN_PASSES',
    'MOCK_VALVE_XY_M',
]
