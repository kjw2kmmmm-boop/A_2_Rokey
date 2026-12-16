"""실행별 IBC 관측을 보관하고 신선한 스냅샷만 제공한다."""

from math import isfinite

from .normal_scheduler import TANK_ORDER, TankObservation


class WorldState:
    """직렬 이벤트 처리기에서 단일 실행의 IBC 관측을 관리한다."""

    def __init__(self, run_id: str) -> None:
        """현재 실행 식별자를 설정한다. 새 실행에는 새 인스턴스를 사용한다."""
        self.run_id = run_id
        self._tanks: dict[str, tuple[float, TankObservation]] = {}

    def observe_tank(
        self, run_id: str, observed_sec: float, observation: TankObservation,
    ) -> bool:
        """같은 실행의 더 최신 관측만 반영하고 반영 여부를 반환한다."""
        if (
            run_id != self.run_id
            or observation.tank_id not in TANK_ORDER
            or not isfinite(observed_sec)
        ):
            return False
        previous = self._tanks.get(observation.tank_id)
        if previous is not None and observed_sec <= previous[0]:
            return False
        self._tanks[observation.tank_id] = observed_sec, observation
        return True

    def snapshot(
        self, now_sec: float, max_age_sec: float,
    ) -> tuple[TankObservation, ...] | None:
        """
        8기 모두 확인되었고 유효할 때 처리 순서대로 관측을 반환한다.

        now_sec와 관측 시각은 같은 시계의 초 단위다. 기준보다 오래되거나
        현재보다 미래인 관측이 하나라도 있으면 스냅샷 생성이 불가능하다.
        """
        if not isfinite(max_age_sec) or max_age_sec <= 0:
            raise ValueError('관측 유효기간은 양의 유한값이어야 합니다.')
        if not isfinite(now_sec) or len(self._tanks) != len(TANK_ORDER):
            return None
        if not all(
            0 <= now_sec - stamp <= max_age_sec for stamp, _ in self._tanks.values()
        ):
            return None
        return tuple(self._tanks[tank_id][1] for tank_id in TANK_ORDER)

    def stale_tank_ids(
        self, now_sec: float, max_age_sec: float,
    ) -> tuple[str, ...]:
        """
        스냅샷에 쓸 수 없는 IBC ID를 TANK_ORDER 순서대로 반환한다.

        관측이 없거나(now_sec 기준), 기준보다 오래됐거나 현재보다 미래인
        IBC가 대상이다. 거부 사유를 운영자에게 알릴 때만 쓰고 판단 자체는
        snapshot()과 같다. 시각 단위는 초다.
        """
        if not isfinite(max_age_sec) or max_age_sec <= 0:
            raise ValueError('관측 유효기간은 양의 유한값이어야 합니다.')
        if not isfinite(now_sec):
            return tuple(TANK_ORDER)
        return tuple(
            tank_id for tank_id in TANK_ORDER
            if tank_id not in self._tanks
            or not 0 <= now_sec - self._tanks[tank_id][0] <= max_age_sec
        )
