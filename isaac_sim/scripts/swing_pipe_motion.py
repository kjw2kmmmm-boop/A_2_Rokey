"""검토 씬의 배관 동작을 Task 요청 시점부터 재생한다."""

from bisect import bisect_right
from dataclasses import dataclass

ROTATION_DURATION_SEC = 10.0
_MOTION_SEGMENTS = {
    'deploy': ((72, 132, True), (132, 168, False)),
    'rollback': ((312, 348, False), (348, 408, True)),
}
_ASSET_SIDES = {'A': 'North', 'B': 'South'}
_TRACKS = (('Swing', 'xformOp:rotateZ'), ('Coupler', 'xformOp:rotateZ'),
           ('Coupler', 'xformOp:translate:stroke'))


@dataclass(frozen=True)
class _Motion:
    kind: str
    started_sec: float


class SwingPipeMotion:
    """검토 씬의 기존 타임샘플을 세션 레이어의 운동 명령으로 적용한다."""

    def __init__(self, stage) -> None:
        self._stage = stage
        self._codes_per_sec = stage.GetTimeCodesPerSecond()
        self._segments = {
            kind: tuple((start, end, ROTATION_DURATION_SEC if rotation
                         else (end - start) / self._codes_per_sec)
                        for start, end, rotation in segments)
            for kind, segments in _MOTION_SEGMENTS.items()
        }
        self._tracks = {}
        self._moving: dict[str, _Motion] = {}
        self._pose = dict.fromkeys(_ASSET_SIDES, 'folded')
        for station, side in _ASSET_SIDES.items():
            tracks = []
            for child, name in _TRACKS:
                prim = stage.GetPrimAtPath(f'/World/SwingFill/{side}/{child}')
                attr = prim.GetAttribute(name) if prim else None
                if not attr or len(attr.GetTimeSamples()) < 2:
                    raise ValueError(f'검토 씬 배관 타임샘플이 없습니다. {station}/{child}/{name}')
                times = attr.GetTimeSamples()
                tracks.append((attr, times, [attr.Get(time) for time in times]))
            self._tracks[station] = tracks
        for station in _ASSET_SIDES:
            self._write_pose(station, self._segments['deploy'][0][0])

    @property
    def rollback_duration_sec(self) -> float:
        """상승과 90도 회전을 합친 시뮬레이션 실행 시간(초)."""
        return sum(duration for _, _, duration in self._segments['rollback'])

    def request(self, station: str, kind: str, now_sec: float) -> None:
        """정지 상태의 배관에 작업 배치 또는 접기 요청을 등록한다."""
        if station not in self._pose or kind not in self._segments:
            raise ValueError('알 수 없는 배관 작업장 또는 동작입니다.')
        if station in self._moving:
            raise ValueError('배관 동작이 진행 중입니다.')
        target = 'deployed' if kind == 'deploy' else 'folded'
        if self._pose[station] != target:
            self._moving[station] = _Motion(kind, now_sec)

    def is_at(self, station: str, pose: str) -> bool:
        """지정한 최종 자세가 적용되었는지 확인한다."""
        return station not in self._moving and self._pose[station] == pose

    def step(self, now_sec: float) -> None:
        """현재 시뮬레이션 시각에 해당하는 배관 자세를 적용한다."""
        for station, motion in tuple(self._moving.items()):
            segments = self._segments[motion.kind]
            elapsed = now_sec - motion.started_sec
            end = segments[-1][1]
            code = end
            for first, last, duration in segments:
                if elapsed < duration:
                    code = first + (last - first) * max(0.0, elapsed / duration)
                    break
                elapsed -= duration
            self._write_pose(station, code)
            if code == end:
                self._pose[station] = 'deployed' if motion.kind == 'deploy' else 'folded'
                del self._moving[station]

    def _write_pose(self, station: str, code: float) -> None:
        from pxr import Usd

        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            for attr, times, values in self._tracks[station]:
                index = min(len(times) - 2, max(0, bisect_right(times, code) - 1))
                lower, upper = times[index:index + 2]
                fraction = min(1.0, max(0.0, (code - lower) / (upper - lower)))
                value = values[index] + (values[index + 1] - values[index]) * fraction
                if not attr.Set(value):
                    raise RuntimeError(f'배관 자세를 적용하지 못했습니다. {station}')
