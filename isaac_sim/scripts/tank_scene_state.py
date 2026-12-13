"""IBC의 실제 위치·연결·주입량으로 Task의 탱크 상태를 만든다."""

from collections.abc import Callable, Mapping
from math import hypot, isfinite

from solvent.facility.fill_model import DEFAULT_TARGET_VOLUME_L, validate_volume_l

from .fill_scene_bridge import FillSceneBridge


def initialize_empty_tank_volumes(stage, tank_paths: Mapping[str, str]) -> None:
    """빈 IBC로 시작함이 확인된 씬의 초깃값을 세션 레이어에 기록한다."""
    from pxr import Sdf, Usd

    prims = [stage.GetPrimAtPath(path) for path in tank_paths.values()]
    if not prims or not all(prims):
        raise ValueError('초기화할 모든 IBC 프림이 씬에 있어야 합니다.')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for prim in prims:
            attr = prim.GetAttribute('fill:volumeLiters')
            if attr and attr.Get() is not None:
                if attr.Get() != 0.0:
                    raise ValueError('기존 주입량이 있는 IBC는 빈 탱크로 초기화할 수 없습니다.')
                continue
            if not prim.CreateAttribute('fill:volumeLiters', Sdf.ValueTypeNames.Double).Set(0.0):
                raise RuntimeError('IBC 주입량을 세션 레이어에 기록하지 못했습니다.')


class TankSceneState:
    """시설 기준 위치와 씬 측정값을 대조해 현재 관측된 탱크만 보고한다."""

    def __init__(self, scene: FillSceneBridge, stage, tank_paths: Mapping[str, str],
                 slots, read_xy: Callable[[str], tuple[float, float] | None], *,
                 read_loaded_tank: Callable[[], str | None], position_tolerance_m: float,
                 read_tank_at: Callable[[str], str | None] | None = None) -> None:
        if not isfinite(position_tolerance_m) or position_tolerance_m <= 0:
            raise ValueError('IBC 위치 허용 거리는 양수여야 합니다.')
        self._scene, self._stage, self._slots = scene, stage, slots
        self._tank_paths, self._read_xy = tank_paths, read_xy
        self._read_loaded_tank = read_loaded_tank
        self._position_tolerance_m = position_tolerance_m
        self._tank_at = read_tank_at

    def __call__(self) -> list[dict]:
        """IBC ID·실제 위치·진행 단계·주입량(L)을 관측해 반환한다."""
        loaded_tank = self._read_loaded_tank()
        rows = []
        for tank_id, path in self._tank_paths.items():
            prim = self._stage.GetPrimAtPath(path)
            xy = self._read_xy(path) if prim else None
            if xy is None:
                continue
            volume = self._read_volume(prim)
            location, phase = self._classify(tank_id, xy, volume, loaded_tank)
            rows.append({'tank_id': tank_id, 'location': location, 'phase': phase,
                         'volume_l': volume})
        return rows

    @staticmethod
    def _read_volume(prim) -> float | None:
        attr = prim.GetAttribute('fill:volumeLiters')
        try:
            return validate_volume_l(attr.Get()) if attr else None
        except ValueError:
            return None

    def _classify(self, tank_id: str, xy: tuple[float, float], volume: float | None,
                  loaded_tank: str | None) -> tuple[str, int]:
        if loaded_tank == tank_id:
            return 'carrier', 2
        sites = [name for name in (tank_id, 'A', 'B')
                 if hypot(xy[0] - self._slots[name].x_m, xy[1] - self._slots[name].y_m)
                 <= self._position_tolerance_m]
        if self._tank_at is not None:
            sites = [name for name in sites if self._tank_at(name) == tank_id]
        if len(sites) != 1 or volume is None:
            return '', 0
        location = sites[0]
        full = volume >= DEFAULT_TARGET_VOLUME_L
        if location == tank_id:
            return location, 6 if full else 1 if volume == 0.0 else 0
        if not full:
            return location, 3
        return location, 5 if self._scene.pipe_at(location, 'folded') else 4
