"""P-02~04 구역 점유와 예약 순서 계산. ROS 명령 발행 및 구동 허가는 호출자 책임."""

from dataclasses import dataclass
from enum import Enum
from math import cos, isfinite, sin

from .reservations import ReservationBook, ReservationConflictError, Resource, ResourceKind


@dataclass(frozen=True)
class Box:
    """map 기준 원점과 전체 길이·폭(m), 원점 yaw(rad), 로컬 중심 및 상대각."""

    x: float
    y: float
    length: float
    width: float
    yaw: float = 0.0
    dx: float = 0.0
    dy: float = 0.0
    angle: float = 0.0

    def __post_init__(self):
        """불완전한 수치로 영역을 생성하지 않는다."""
        if not all(_number(v) for v in vars(self).values()):
            raise ValueError('유한한 좌표·치수·각도가 필요합니다.')
        if min(self.length, self.width) <= 0:
            raise ValueError('길이와 폭은 양수여야 합니다.')

    def center(self):
        """원점 회전에 따라 로컬 오프셋을 map으로 변환한다."""
        c, s = cos(self.yaw), sin(self.yaw)
        return self.x + c*self.dx - s*self.dy, self.y + s*self.dx + c*self.dy

    def axes(self):
        """사각형의 직교 단위축 두 개를 반환한다."""
        t = self.yaw + self.angle
        return (cos(t), sin(t)), (-sin(t), cos(t))

    def radius(self, x, y):
        """지정한 축으로 투영한 반폭을 구한다."""
        (a, b), (c, d) = self.axes()
        return (abs(a*x + b*y)*self.length + abs(c*x + d*y)*self.width) / 2


def _number(value):
    return type(value) in (int, float) and isfinite(value)


def separated(a: Box, b: Box, gap_m: float) -> bool:
    """네 축 중 하나에서 요구 이격량을 엄격히 초과해야 분리로 인정한다."""
    if not _number(gap_m) or gap_m < 0:
        raise ValueError('합산 여유 거리가 필요합니다.')
    ax, ay = a.center()
    bx, by = b.center()
    for x, y in a.axes() + b.axes():
        distance = abs((ax - bx)*x + (ay - by)*y)
        limit = a.radius(x, y) + b.radius(x, y) + gap_m
        if not isfinite(distance) or not isfinite(limit):
            raise ValueError('투영 범위를 확인할 수 없습니다.')
        if distance > limit + 1e-9:
            return True
    return False


class Occupancy(Enum):
    """미확인과 점유, 이탈을 구분한다. CLEAR만 이탈이다."""

    UNKNOWN = 'unknown'
    OCCUPIED = 'occupied'
    CLEAR = 'clear'


@dataclass(frozen=True)
class Sample:
    """현재 구성물 전체의 map 관측. key는 실행·로봇·작업·계획 버전을 포함한다."""

    key: str
    stamp: float
    frame: str
    parts: tuple[Box, ...]
    complete: bool


def occupancy(zone: Box, sample: Sample | None, *, expected_key: str,
              now: float, age_sec: float, gap_m: float) -> Occupancy:
    """누락·시각 역전·이전 계획·불완전한 도구 관측은 이탈 근거로 사용하지 않는다."""
    if not isinstance(sample, Sample) or not isinstance(zone, Box):
        return Occupancy.UNKNOWN
    if (not isinstance(expected_key, str) or not expected_key.strip()
            or sample.key != expected_key or sample.frame != 'map'
            or not isinstance(sample.parts, tuple) or not sample.parts):
        return Occupancy.UNKNOWN
    try:
        if (not all(_number(v) for v in (now, age_sec, sample.stamp))
                or sample.stamp < 0 or age_sec <= 0
                or not 0 <= now - sample.stamp <= age_sec):
            return Occupancy.UNKNOWN
        complete = sample.complete is True
        for part in sample.parts:
            if not isinstance(part, Box):
                complete = False
            elif not separated(zone, part, gap_m):
                return Occupancy.OCCUPIED
        return Occupancy.CLEAR if complete else Occupancy.UNKNOWN
    except (ValueError, OverflowError):
        return Occupancy.UNKNOWN


@dataclass(frozen=True)
class Request:
    """한 구간에 필요한 모든 구역과 해당 구간의 분리 확인 결과."""

    owner: str
    zones: tuple[str, ...]
    path_clear: bool


def claim_next(book: ReservationBook, *, master: Request | None,
               lift: Request | None, normal_enabled: bool) -> tuple[str, ...]:
    """TM 한 주기에서 신규 요청을 함께 처리한다. 기존 예약을 강제로 회수하지 않는다."""
    if normal_enabled is not True:
        return ()
    requests = [r for r in (master, lift) if r is not None]
    for r in requests:
        if (not isinstance(r, Request) or not isinstance(r.owner, str)
                or not r.owner.strip() or not isinstance(r.zones, tuple) or not r.zones
                or any(not isinstance(z, str) or not z.strip() for z in r.zones)):
            return ()
    if len({r.owner for r in requests}) != len(requests):
        return ()
    claimed = []
    for r in requests:
        if r.path_clear is not True:
            continue
        if r is lift and master and set(master.zones).intersection(lift.zones):
            # 마스터가 기존 점유 해제를 기다릴 때 다음 경합 구간을 선점하지 않는다.
            continue
        try:
            book.claim(r.owner, [Resource(ResourceKind.ZONE, z) for z in r.zones])
        except ReservationConflictError:
            continue
        claimed.append(r.owner)
    return tuple(claimed)
