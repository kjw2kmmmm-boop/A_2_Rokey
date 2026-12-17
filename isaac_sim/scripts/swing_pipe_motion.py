"""검토 씬의 배관 동작을 Task 요청 시점부터 재생한다."""

from bisect import bisect_right
from dataclasses import dataclass
from math import hypot, isfinite

ROTATION_DURATION_SEC = 5.0  # 시연: 2배 속도 (원래 10.0)
_MOTION_SEGMENTS = {
    'deploy': ((72, 132, True), (132, 168, False)),
    'fold': ((312, 348, False), (348, 408, True)),
}
# 창고 씬(solvent_warehouse.usda)에서 스윙 배관은 작업장 Xform 아래에 있다. 스크립트는 이 경로 하나만 본다.
SWING_FILL_ROOTS = {'A': '/World/IBC/Filling/North_4/SwingFill',
                    'B': '/World/IBC/Filling/South_4/SwingFill'}
_STROKE = 'xformOp:translate:stroke'
_TRACKS = (('Swing', 'xformOp:rotateZ'), ('Coupler', 'xformOp:rotateZ'),
           ('Coupler', _STROKE))


@dataclass(frozen=True)
class _Motion:
    kind: str
    started_sec: float


class SwingPipeMotion:
    """검토 씬의 기존 타임샘플을 세션 레이어의 운동 명령으로 적용한다."""

    def __init__(self, stage, *, extra_drop_m: float = 0.0, sample_stage=None) -> None:
        if not isfinite(extra_drop_m) or extra_drop_m < 0:
            raise ValueError('커플러 추가 하강량은 0 이상의 유한한 값이어야 합니다.')
        self._stage = stage
        sample_stage = stage if sample_stage is None else sample_stage
        self._codes_per_sec = sample_stage.GetTimeCodesPerSecond()
        self._segments = {}
        self._tracks = {}
        self._moving: dict[str, _Motion] = {}
        self._seating_offsets = {}
        self.measure_seating = None
        self._last_pose_code = {}
        self._pose = dict.fromkeys(SWING_FILL_ROOTS, 'folded')
        for station, root in SWING_FILL_ROOTS.items():
            tracks = []
            scale = 1.0
            for child, name in _TRACKS:
                prim = stage.GetPrimAtPath(f'{root}/{child}')
                attr = prim.GetAttribute(name) if prim else None
                sample_prim = sample_stage.GetPrimAtPath(f'{root}/{child}')
                sample = sample_prim.GetAttribute(name) if sample_prim else None
                if not attr or not sample or len(sample.GetTimeSamples()) < 2:
                    raise ValueError(f'검토 씬 배관 타임샘플이 없습니다. {station}/{child}/{name}')
                times = sample.GetTimeSamples()
                values = [sample.Get(time) for time in times]
                if name == _STROKE and extra_drop_m:
                    raised_z, lowered_z = (sample.Get(code)[2] for code in (132, 168))
                    stroke_m = raised_z - lowered_z
                    if not isfinite(stroke_m) or stroke_m <= 0:
                        raise ValueError(f'커플러 원본 하강 거리가 유효하지 않습니다. {station}')
                    scale = 1 + extra_drop_m / stroke_m
                    values = [type(value)(value[0], value[1], raised_z +
                                          (value[2] - raised_z) * scale) for value in values]
                tracks.append((attr, times, values))
            self._segments[station] = {
                kind: tuple((start, end, ROTATION_DURATION_SEC if rotation
                             else (end - start) / self._codes_per_sec * scale / 2.0)
                            for start, end, rotation in segments)
                for kind, segments in _MOTION_SEGMENTS.items()
            }
            self._tracks[station] = tracks
        for station in SWING_FILL_ROOTS:
            self._write_pose(station, self._segments[station]['deploy'][0][0])

    def set_seating_offset(self, station, offset):
        """접힌 배관의 최종 안착 보정량을 커플러 로컬 좌표(m)로 등록한다."""
        dx, dy, dz = offset
        if (not self.is_at(station, 'folded')
                or not all(isfinite(value) for value in offset)
                or hypot(dx, dy) > .025 or abs(dz) > .025):
            raise ValueError('접힌 배관에서만 허용 범위 내 안착 보정을 등록할 수 있습니다.')
        self._seating_offsets[station] = tuple(offset)

    @property
    def fold_duration_sec(self) -> float:
        """상승과 90도 회전을 합친 시뮬레이션 실행 시간(초)."""
        return max(sum(duration for _, _, duration in segments['fold'])
                   for segments in self._segments.values())

    def request(self, station: str, kind: str, now_sec: float) -> None:
        """정지 상태의 배관에 작업 배치 또는 접기 요청을 등록한다."""
        if station not in self._pose or kind not in _MOTION_SEGMENTS:
            raise ValueError('알 수 없는 배관 작업장 또는 동작입니다.')
        if station in self._moving:
            raise ValueError('배관 동작이 진행 중입니다.')
        if self._pose[station] == 'interrupted':
            raise ValueError('중간 자세에서 멈춘 배관은 씬 초기화가 필요합니다.')
        target = 'deployed' if kind == 'deploy' else 'folded'
        if self._pose[station] != target:
            if kind == 'deploy' and self.measure_seating is not None:
                self._seating_offsets.pop(station, None)
            self._moving[station] = _Motion(kind, now_sec)

    def is_at(self, station: str, pose: str) -> bool:
        """지정한 최종 자세가 적용되었는지 확인한다."""
        return station not in self._moving and self._pose[station] == pose

    def stop(self, station: str) -> None:
        """현재 자세에서 멈추고 중간 자세의 자동 재시작을 차단한다."""
        if self._moving.pop(station, None) is not None:
            self._pose[station] = 'interrupted'

    def step(self, now_sec: float) -> None:
        """현재 시뮬레이션 시각에 해당하는 배관 자세를 적용한다."""
        for station, motion in tuple(self._moving.items()):
            segments = self._segments[station][motion.kind]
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

        swing, coupler, stroke = self._tracks[station]
        # 회전 암과 커플러는 같은 축 각도를 공유한다. 스트로크는 별도로 적용한다.
        def interpolate(track):
            _, times, values = track
            index = min(len(times) - 2, max(0, bisect_right(times, code) - 1))
            lower, upper = times[index:index + 2]
            fraction = min(1.0, max(0.0, (code - lower) / (upper - lower)))
            return values[index] + (values[index + 1] - values[index]) * fraction

        rotation = interpolate(swing)
        translation = interpolate(stroke)
        previous = self._last_pose_code.get(station, 0.)
        self._last_pose_code[station] = code
        if self.measure_seating is not None and 134. <= previous < code <= 142.:
            attr, times, values = stroke
            endpoint = values[times.index(168.)]
            offset = self.measure_seating(station, attr.GetPrim(), attr.Get(), endpoint, previous)
            if (offset is not None and all(isfinite(value) for value in offset)
                    and hypot(*offset[:2]) <= .025 and abs(offset[2]) <= .025):
                self._seating_offsets[station] = tuple(offset)
        if station in self._seating_offsets:
            fraction = min(1., max(0., (code - 132.) / 36.), max(0., (348. - code) / 36.))
            if self.measure_seating is not None and code <= 168.:
                # 접촉 전에 정렬을 마친 뒤 최종 자세까지 유지한다.
                fraction = min(1., max(0., (code - 134.) / 12.))
            translation += type(translation)(*(fraction * v for v in self._seating_offsets[station]))
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            for attr, value in ((swing[0], rotation), (coupler[0], rotation),
                                (stroke[0], translation)):
                if not attr.Set(value):
                    raise RuntimeError(f'배관 자세를 적용하지 못했습니다. {station}')
