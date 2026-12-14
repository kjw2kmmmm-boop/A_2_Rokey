"""
멀티-CCTV 누출 이벤트 중복 억제 및 바닥 범위 통합 (순수 Python, ROS 비의존).

여러 CCTV가 같은 누출(바닥 + 탱크 표면 포함)을 시간차를 두고 감지해도,
map 좌표 기준으로 가까운 활성 누출이면 처음 부여한 대표 event_id 하나로 묶는다.
- /leak_event: 새 사건일 때만 1회 발행 (작업 중 추가 CCTV 감지로 HOLD 걸리는 문제 방지)
- /leak_detector/spill: 같은 대표 event_id로 현재 보이는 카메라들의 바닥 범위를 합집합 발행
- 해제: 해당 사건에 묶인 모든 카메라에서 사라졌을 때만 비워, 이후 재발 누출은 다시 감지
"""
from dataclasses import dataclass, field
import math
from typing import Any, Optional

Bounds = tuple[float, float, float, float]  # (x_min_m, y_min_m, x_max_m, y_max_m)
PointXY = tuple[float, float]              # (x_m, y_m)
SourceKey = tuple[str, str, int]           # (camera_id, zone, region_id)


def _finite_xy(point: Optional[PointXY]) -> bool:
    return (point is not None and len(point) == 2
            and math.isfinite(point[0]) and math.isfinite(point[1]))


def _finite_bounds(bounds: Optional[Bounds]) -> bool:
    return (bounds is not None and len(bounds) == 4
            and all(math.isfinite(v) for v in bounds)
            and bounds[0] <= bounds[2] and bounds[1] <= bounds[3])


def _bounds_center(bounds: Bounds) -> PointXY:
    return ((bounds[0] + bounds[2]) * 0.5, (bounds[1] + bounds[3]) * 0.5)


def _bounds_overlap(a: Bounds, b: Bounds, margin_m: float) -> bool:
    return (a[0] - margin_m <= b[2] and b[0] - margin_m <= a[2]
            and a[1] - margin_m <= b[3] and b[1] - margin_m <= a[3])


def _union_bounds(items: list[Bounds]) -> Bounds:
    return (
        min(b[0] for b in items),
        min(b[1] for b in items),
        max(b[2] for b in items),
        max(b[3] for b in items),
    )


@dataclass(frozen=True)
class MergeDecision:
    """확정 감지 1건의 병합 판정 결과."""

    event_id: str
    is_new_event: bool
    distance_m: Optional[float] = None


@dataclass(frozen=True)
class MergedSpill:
    """발행할 통합 바닥 누출 범위 (대표 event_id 1건)."""

    event_id: str
    camera_id: str
    bounds: Bounds
    stamp_sec: float
    stamp_msg: Any


@dataclass
class _FloorObservation:
    camera_id: str
    bounds: Bounds
    stamp_sec: float
    stamp_msg: Any


@dataclass
class _GlobalLeakTrack:
    event_id: str
    primary_camera_id: str
    anchor_xy: Optional[PointXY]
    sources: set[SourceKey] = field(default_factory=set)
    floor_obs: dict[SourceKey, _FloorObservation] = field(default_factory=dict)
    last_floor_xy: Optional[PointXY] = None
    last_floor_bounds: Optional[Bounds] = None
    floor_dirty: bool = False
    latest_floor_t: float = float('-inf')
    last_spill_sent_t: float = float('-inf')

    def reference_points(self) -> list[PointXY]:
        """비교 기준 좌표 목록 (초기 위치 + 최신 바닥 중심)."""
        points: list[PointXY] = []
        if self.anchor_xy is not None:
            points.append(self.anchor_xy)
        if self.last_floor_xy is not None:
            points.append(self.last_floor_xy)
        return points


class MultiCameraLeakMerger:
    """
    map 좌표 기준으로 여러 CCTV의 확정 누출을 하나의 사건(event_id)으로 묶는다.

    merge_distance_m 가 0.0 이면 병합을 끄고 카메라·영역마다 독립 event_id 를 쓴다.
    """

    def __init__(self, merge_distance_m: float = 1.2,
                 bounds_margin_m: Optional[float] = None,
                 floor_union_window_sec: float = 2.0) -> None:
        """
        병합 기준을 초기화한다.

        merge_distance_m: 같은 누출로 묶을 최대 중심 거리 (m). 0 이상 (0이면 끔).
        bounds_margin_m: 바닥 사각형 겹침 허용 여유 (m). None이면 min(0.5, merge_distance_m * 0.5).
        floor_union_window_sec: 여러 카메라 바닥 범위를 합집합할 때 유효로 볼 시간 창 (s).
        """
        if not math.isfinite(merge_distance_m) or merge_distance_m < 0.0:
            raise ValueError('merge_distance_m 는 0 이상의 유한값이어야 합니다')
        if not math.isfinite(floor_union_window_sec) or floor_union_window_sec <= 0.0:
            raise ValueError('floor_union_window_sec 는 양의 유한값이어야 합니다')
        if bounds_margin_m is None:
            bounds_margin_m = min(0.5, merge_distance_m * 0.5)
        if not math.isfinite(bounds_margin_m) or bounds_margin_m < 0.0:
            raise ValueError('bounds_margin_m 는 0 이상의 유한값이어야 합니다')
        self.merge_distance_m = float(merge_distance_m)
        self.bounds_margin_m = float(bounds_margin_m)
        self.floor_union_window_sec = float(floor_union_window_sec)
        self._tracks: dict[str, _GlobalLeakTrack] = {}
        self._source_to_event: dict[SourceKey, str] = {}

    @property
    def active_event_ids(self) -> tuple[str, ...]:
        """현재 활성 중인 대표 event_id 목록."""
        return tuple(self._tracks.keys())

    def event_id_for(self, source_key: SourceKey) -> Optional[str]:
        """이미 귀속된 source_key의 대표 event_id. 없으면 None."""
        return self._source_to_event.get(source_key)

    def register_confirmed(
        self,
        source_key: SourceKey,
        raw_event_id: str,
        where: Optional[PointXY],
        bounds: Optional[Bounds],
    ) -> MergeDecision:
        """
        새로 확정된 감지를 기존 활성 사건에 병합하거나 새 사건으로 등록한다.

        이미 같은 source_key가 등록돼 있으면 기존 대표 event_id를 돌려주고 is_new_event=False.
        """
        existing_id = self._source_to_event.get(source_key)
        if existing_id is not None and existing_id in self._tracks:
            return MergeDecision(existing_id, False, 0.0)

        clean_xy = where if _finite_xy(where) else None
        clean_bounds = bounds if _finite_bounds(bounds) else None
        if clean_xy is None and clean_bounds is not None:
            clean_xy = _bounds_center(clean_bounds)

        matched, dist = self._find_match(clean_xy, clean_bounds)
        if matched is not None:
            matched.sources.add(source_key)
            self._source_to_event[source_key] = matched.event_id
            if clean_bounds is not None and matched.last_floor_bounds is None:
                matched.last_floor_bounds = clean_bounds
                matched.last_floor_xy = _bounds_center(clean_bounds)
            return MergeDecision(matched.event_id, False, dist)

        track = _GlobalLeakTrack(
            event_id=raw_event_id,
            primary_camera_id=source_key[0],
            anchor_xy=clean_xy,
            sources={source_key},
            last_floor_xy=_bounds_center(clean_bounds) if clean_bounds is not None else None,
            last_floor_bounds=clean_bounds,
        )
        self._tracks[raw_event_id] = track
        self._source_to_event[source_key] = raw_event_id
        return MergeDecision(raw_event_id, True, None)

    def _find_match(
        self,
        where: Optional[PointXY],
        bounds: Optional[Bounds],
    ) -> tuple[Optional[_GlobalLeakTrack], Optional[float]]:
        """가장 가까운 기존 활성 트랙을 찾는다. 위치가 없거나 병합이 꺼져 있으면 (None, None)."""
        if self.merge_distance_m <= 0.0 or (where is None and bounds is None):
            return None, None
        best_track: Optional[_GlobalLeakTrack] = None
        best_dist = float('inf')
        for track in self._tracks.values():
            refs = track.reference_points()
            if not refs and track.last_floor_bounds is None:
                continue
            dist = (min(math.hypot(where[0] - rx, where[1] - ry) for rx, ry in refs)
                    if where is not None and refs else float('inf'))
            overlaps = (bounds is not None and track.last_floor_bounds is not None
                        and _bounds_overlap(track.last_floor_bounds, bounds, self.bounds_margin_m))
            if dist <= self.merge_distance_m or overlaps:
                score = dist if math.isfinite(dist) else 0.0
                if score < best_dist:
                    best_dist = score
                    best_track = track
        if best_track is None:
            return None, None
        return best_track, (best_dist if math.isfinite(best_dist) else 0.0)

    def update_floor_bounds(
        self,
        source_key: SourceKey,
        bounds: Bounds,
        stamp_sec: float,
        stamp_msg: Any = None,
    ) -> Optional[str]:
        """이번 프레임에서 실제로 보인 확정 바닥 누출의 범위를 대표 트랙에 기록한다."""
        if not _finite_bounds(bounds) or not math.isfinite(stamp_sec):
            return None
        event_id = self._source_to_event.get(source_key)
        if event_id is None:
            return None
        track = self._tracks.get(event_id)
        if track is None:
            return None
        track.floor_obs[source_key] = _FloorObservation(
            camera_id=source_key[0], bounds=bounds, stamp_sec=stamp_sec, stamp_msg=stamp_msg)
        track.latest_floor_t = max(track.latest_floor_t, stamp_sec)
        track.floor_dirty = True
        fresh = self._fresh_floor_observations(track, track.latest_floor_t)
        if fresh:
            union = _union_bounds([obs.bounds for obs in fresh])
            track.last_floor_bounds = union
            track.last_floor_xy = _bounds_center(union)
        return event_id

    def sync_camera_sources(self, camera_id: str, active_keys: set[SourceKey]) -> list[str]:
        """
        특정 카메라에서 더 이상 확정 상태가 아닌 source를 제거한다.

        카메라 영상이 끊긴(stale) 경우에는 호출하지 않는다.
        모든 카메라에서 사라진 트랙은 제거하고, 닫힌 event_id 목록을 반환한다.
        """
        stale_keys = [k for k in list(self._source_to_event)
                      if k[0] == camera_id and k not in active_keys]
        closed: list[str] = []
        for key in stale_keys:
            event_id = self._source_to_event.pop(key)
            track = self._tracks.get(event_id)
            if track is None:
                continue
            track.sources.discard(key)
            track.floor_obs.pop(key, None)
            if not track.sources:
                self._tracks.pop(event_id, None)
                closed.append(event_id)
        return closed

    def due_spills(self, period_sec: float) -> list[MergedSpill]:
        """발행 주기가 도래한 통합 바닥 누출 범위 목록을 반환한다."""
        result: list[MergedSpill] = []
        for track in self._tracks.values():
            if not track.floor_dirty:
                continue
            if track.latest_floor_t - track.last_spill_sent_t < period_sec:
                continue
            fresh = self._fresh_floor_observations(track, track.latest_floor_t)
            if not fresh:
                track.floor_dirty = False
                continue
            union = _union_bounds([obs.bounds for obs in fresh])
            latest_obs = max(fresh, key=lambda o: o.stamp_sec)
            cam_id = (track.primary_camera_id
                      if any(o.camera_id == track.primary_camera_id for o in fresh)
                      else latest_obs.camera_id)
            track.last_floor_bounds = union
            track.last_floor_xy = _bounds_center(union)
            track.last_spill_sent_t = track.latest_floor_t
            track.floor_dirty = False
            result.append(MergedSpill(
                event_id=track.event_id,
                camera_id=cam_id,
                bounds=union,
                stamp_sec=track.latest_floor_t,
                stamp_msg=latest_obs.stamp_msg,
            ))
        return result

    def _fresh_floor_observations(
        self, track: _GlobalLeakTrack, ref_t: float,
    ) -> list[_FloorObservation]:
        return [obs for obs in track.floor_obs.values()
                if ref_t - obs.stamp_sec <= self.floor_union_window_sec]
