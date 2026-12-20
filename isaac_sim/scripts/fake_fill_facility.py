"""
지게차 전체 사이클(forklift_full_cycle.py)에서 쓰는 가짜 주입 시설. Isaac 없이 시험할 수 있게 순수 Python 이다.

우리 통합 씬에는 실제 주입 공급 제어기(fill_scene_bridge)가 없다. 그래서 Task Manager 가 보내는 시설 동작을
시간만 흘려서 흉내 낸다. 배관 USD(PipePose)는 움직이지 않는다 (움직이면 팀 지게차 clear() 가 이송을 막는다).

  CONNECT    배관 전개 + 연결: pipe_motion_sec 뒤 연결됨
  FILL       현재량에서 target_l 까지 fill_sec_per_tank 동안 (한 기를 채우는 데 걸리는 시간 기준)
  DISCONNECT 배관 접기: pipe_motion_sec 뒤 접힘
  ROLLBACK   DISCONNECT 와 같다

S 쪽 탱크(prefilled)는 "이미 채웠다"고 본다. 다만 Task Manager 는 시작 전에 6기 모두 EMPTY·제자리여야 READY 가
되므로, 첫 지게차 명령(=실행 시작 확인)이 올 때까지는 EMPTY 로 보이다가 그 뒤부터 가득 찬 RETURNED 로 보인다.
지게차는 한 대라 첫 명령(N_1 배달)이 끝나기 전에는 S 가 배정될 수 없다.
"""
from collections.abc import Callable
from dataclasses import dataclass
from math import inf, isfinite
from typing import Optional

STATIONS = ('A', 'B')
FULL_L = 900.0                  # Task Manager target_fill_l 과 같다
FILL_SEC_PER_TANK = 20.0        # 빈 탱크 한 기를 가득 채우는 시뮬레이션 시간 (사용자 결정 2026-12-17)
PIPE_MOTION_SEC = 3.0           # 배관 전개·접기 흉내 시간 (시뮬레이션 s)
PREFILLED = ('S_1', 'S_2', 'S_3')

# TankState.msg 의 PHASE_* 값
PHASE_UNKNOWN, PHASE_EMPTY, PHASE_IN_TRANSIT, PHASE_PLACED = 0, 1, 2, 3
PHASE_FULL, PHASE_DISCONNECTED, PHASE_RETURNED = 4, 5, 6


@dataclass
class _Site:
    tank_id: Optional[str] = None        # 배관이 연결됐거나 연결 중인 탱크
    connected: bool = False              # 움직임이 끝난 뒤의 배관 상태
    moving_until: float = -inf           # 배관이 움직이는 중이면 끝나는 시각
    target_l: Optional[float] = None     # 주입 중이면 목표량
    flowing: bool = False


class FakeFillFacility:
    """작업장 A/B 의 배관·주입 상태와 탱크별 주입량을 시뮬레이션 시각으로 흉내 낸다."""

    def __init__(self, clock: Callable[[], float], tank_ids, *, full_l: float = FULL_L,
                 fill_sec_per_tank: float = FILL_SEC_PER_TANK, pipe_motion_sec: float = PIPE_MOTION_SEC,
                 prefilled=PREFILLED) -> None:
        """clock: 시뮬레이션 시각(s)을 돌려주는 함수. tank_ids: 다루는 탱크 ID 들."""
        if not all(isfinite(v) and v > 0 for v in (full_l, fill_sec_per_tank, pipe_motion_sec)):
            raise ValueError('가득 찬 양, 주입 시간, 배관 시간은 양의 유한값이어야 합니다')
        unknown = set(prefilled) - set(tank_ids)
        if unknown:
            raise ValueError(f'미리 채울 탱크가 목록에 없습니다: {sorted(unknown)}')
        self._clock = clock
        self.full_l, self.rate_lps, self.pipe_motion_sec = full_l, full_l / fill_sec_per_tank, pipe_motion_sec
        self.prefilled = tuple(prefilled)
        self.volumes = {tank_id: 0.0 for tank_id in tank_ids}
        self.released = False
        self._sites = {site: _Site() for site in STATIONS}
        self._last = None

    # ---- 시간 진행 --------------------------------------------------------------------------------------------
    def advance(self) -> None:
        """매 프레임 부른다. 주입량을 늘리고 배관 움직임을 끝낸다."""
        now = self._clock()
        dt = 0.0 if self._last is None else max(0.0, now - self._last)
        self._last = now
        for site in self._sites.values():
            if site.flowing and site.tank_id is not None:
                volume = min(site.target_l, self.volumes[site.tank_id] + self.rate_lps * dt)
                self.volumes[site.tank_id] = volume
                if volume >= site.target_l:
                    site.flowing, site.target_l = False, None
            if site.moving_until <= now:
                site.moving_until = -inf

    def release_prefilled(self) -> bool:
        """S 쪽을 가득 찬 상태로 바꾼다 (첫 지게차 명령 때). 처음 바꿨으면 True."""
        if self.released:
            return False
        self.released = True
        for tank_id in self.prefilled:
            self.volumes[tank_id] = self.full_l
        return True

    # ---- 시설 동작 --------------------------------------------------------------------------------------------
    def connect(self, station: str, tank_id: str) -> None:
        """배관을 펴서 tank_id 에 연결하기 시작한다."""
        site = self._idle(station)
        if site.connected:
            raise ValueError(f'{station} 배관이 이미 연결돼 있습니다')
        if tank_id not in self.volumes:
            raise ValueError(f'모르는 탱크: {tank_id}')
        site.tank_id, site.connected = tank_id, True
        site.moving_until = self._clock() + self.pipe_motion_sec

    def fold(self, station: str) -> None:
        """배관을 접기 시작한다. 공급은 멈춘다."""
        site = self._sites[station]
        site.flowing, site.target_l = False, None
        site.tank_id, site.connected = None, False
        site.moving_until = self._clock() + self.pipe_motion_sec

    def begin_fill(self, station: str, tank_id: str, target_l: float) -> None:
        """연결된 tank_id 를 target_l(L)까지 채우기 시작한다."""
        site = self._idle(station)
        if not site.connected or site.tank_id != tank_id:
            raise ValueError(f'{station} 에 {tank_id} 가 연결돼 있지 않습니다')
        if not isfinite(target_l) or not 0 < target_l <= self.full_l:
            raise ValueError(f'주입 목표량이 잘못됐습니다: {target_l}')
        if self.volumes[tank_id] < target_l:
            site.flowing, site.target_l = True, target_l

    def stop(self, station: str) -> None:
        """공급을 멈춘다 (차단·정지). 이미 들어간 양은 남는다."""
        site = self._sites[station]
        site.flowing, site.target_l = False, None

    def _idle(self, station: str) -> _Site:
        if station not in self._sites:
            raise ValueError(f'모르는 작업장: {station}')
        site = self._sites[station]
        if site.flowing or site.moving_until != -inf:
            raise ValueError(f'{station} 이 아직 다른 동작 중입니다')
        return site

    # ---- 관측 -------------------------------------------------------------------------------------------------
    def connected_tank(self, station: str) -> Optional[str]:
        """배관 연결이 끝난 탱크. 움직이는 중이거나 접혀 있으면 None."""
        site = self._sites[station]
        return site.tank_id if site.connected and site.moving_until == -inf else None

    def folded(self, station: str) -> bool:
        """배관이 접혀서 멈춰 있으면 True."""
        site = self._sites[station]
        return not site.connected and site.moving_until == -inf

    def flowing(self, station: str) -> bool:
        """공급이 흐르는 중이면 True."""
        return self._sites[station].flowing

    def volume_at(self, station: str) -> float:
        """연결된 탱크의 주입량 (L). 없으면 0."""
        tank_id = self._sites[station].tank_id
        return self.volumes[tank_id] if tank_id is not None else 0.0

    def observation(self, station: str) -> tuple:
        """관측값 (StationObservation 의 supply_flowing, pipe_connected, volume_l, remaining_fill_sec). 움직이는 중이면 None."""
        site = self._sites[station]
        connected = None if site.moving_until != -inf else site.connected
        volume = self.volume_at(station) if site.tank_id is not None else None
        remaining = None
        if site.flowing and site.tank_id is not None:
            remaining = max(0.0, (site.target_l - self.volumes[site.tank_id]) / self.rate_lps)
        return site.flowing, connected, volume, remaining

    def tank_phase(self, tank_id: str, location: str) -> int:
        """탱크 자리(제자리 = tank_id, A/B, carrier, '')와 주입량으로 TankState 단계를 정한다 (mock_world 와 같은 규칙)."""
        if not location:
            return PHASE_UNKNOWN
        full = self.volumes[tank_id] >= self.full_l
        if location == 'carrier':
            return PHASE_IN_TRANSIT
        if location in STATIONS:
            site = self._sites[location]
            if site.tank_id == tank_id and site.connected:
                return PHASE_FULL if full else PHASE_PLACED
            return PHASE_DISCONNECTED if full else PHASE_PLACED
        if location == tank_id:
            return PHASE_RETURNED if full else PHASE_EMPTY
        return PHASE_UNKNOWN
