"""지게차 장착 카메라로 노란 중심선을 관측해 기록하는 확인용 모니터.

주행 판단에는 끼어들지 않는다. 1차 통합 첫 주행에서 카메라 시야와 선 검출
보정값(near_x, far_x)이 맞는지 확인하는 용도다. 정지 조건으로 쓰는 것은
보정이 끝난 뒤에 결정한다.

기록 형식(JSON Lines, 한 줄 = 한 카메라 한 프레임):
    {"sim_time_s", "camera", "step", "pose": [x_m, y_m, yaw_rad],
     "line": null | {"near_x", "far_x", "aligned"}, "error": null | str}
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from math import atan2, isfinite, pi
from pathlib import Path
from typing import Callable, Optional

import numpy as np

from solvent.vision.forklift_line_jog import LineCalibration, observe_yellow_line

# 팀 씬(forklift_navigation_review.usda)의 카메라 프림. 주행 중 노란선이 보이는 두 대만 쓴다.
LINE_CAMERAS = {
    'upper_front': '/World/Forklift/body/UpperFrontCamera',
    'rear': '/World/Forklift/body/RearCamera',
}


@dataclass(frozen=True)
class MonitorConfig:
    """관측 주기(s), 영상 크기(px), 선 정렬 보정값."""

    period_sec: float = 0.2
    width_px: int = 320
    height_px: int = 180
    calibration: LineCalibration = LineCalibration(require_dashes=True)

    def __post_init__(self) -> None:
        """잘못된 주기·크기로 렌더링 부하가 커지지 않게 막는다."""
        if (not isfinite(self.period_sec) or not 0.05 <= self.period_sec <= 5.0
                or not 40 <= self.width_px <= 1280 or not 40 <= self.height_px <= 960):
            raise ValueError('카메라 모니터 주기 또는 영상 크기가 잘못됐습니다.')


def line_record(camera: str, rgb: Optional[np.ndarray], calibration: LineCalibration, *,
                sim_time_s: float, step: str,
                pose: Optional[tuple[float, float, float]]) -> dict:
    """한 프레임의 노란선 관측을 기록용 dict로 만든다. 영상이 없거나 잘못되면 error에 적는다."""
    record = {'sim_time_s': round(float(sim_time_s), 3), 'camera': camera, 'step': step,
              'pose': None if pose is None else [round(float(value), 3) for value in pose],
              'line': None, 'error': None}
    if rgb is None or getattr(rgb, 'size', 0) == 0:
        record['error'] = 'no_frame'
        return record
    try:
        observation = observe_yellow_line(np.ascontiguousarray(rgb[:, :, :3]), calibration)
    except ValueError as error:
        record['error'] = str(error)
        return record
    if observation is not None:
        record['line'] = {'near_x': round(observation.near_x, 4),
                          'far_x': round(observation.far_x, 4),
                          'aligned': observation.aligned}
    return record


def yaw_from_quaternion(quaternion) -> float:
    """Isaac 차체 자세(w, x, y, z)를 지게차 진행 방향 yaw(rad)로 바꾼다.

    저작된 지게차는 로컬 -X가 정면이라 π를 더한다(forklift_cycle과 같은 규칙).
    """
    w, x, y, z = (float(value) for value in quaternion)
    return atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z)) + pi


class CameraLineMonitor:
    """Isaac 업데이트 루프에서 주기적으로 카메라를 읽어 기록한다."""

    def __init__(self, cameras: dict, read_pose: Callable[[], tuple[float, float, float]],
                 read_step: Callable[[], str], now: Callable[[], float],
                 log_path: Path, config: MonitorConfig) -> None:
        """카메라 객체(get_rgba 제공), 자세·단계·시각 조회 함수, 기록 파일을 받는다."""
        self._cameras, self._read_pose, self._read_step = cameras, read_pose, read_step
        self._now, self._config = now, config
        self.log_path = Path(log_path)
        self._next_sec = float('-inf')
        self._subscription = None
        self.last: dict[str, dict] = {}

    def poll(self) -> None:
        """주기가 됐으면 각 카메라를 한 번씩 읽어 기록한다. 예외는 기록하고 삼키지 않는다."""
        now = float(self._now())
        if now < self._next_sec:
            return
        self._next_sec = now + self._config.period_sec
        try:
            pose = self._read_pose()
            step = self._read_step()
        except (RuntimeError, TypeError, ValueError) as error:
            pose, step = None, f'unknown:{error}'
        if pose is not None and not all(map(isfinite, pose)):
            pose = None
        with self.log_path.open('a', encoding='utf-8') as stream:
            for name, camera in self._cameras.items():
                try:
                    rgb = camera.get_rgba()
                    record = line_record(name, rgb, self._config.calibration,
                                         sim_time_s=now, step=step, pose=pose)
                except (RuntimeError, TypeError, ValueError, AttributeError) as error:
                    record = {'sim_time_s': round(now, 3), 'camera': name, 'step': step,
                              'pose': None, 'line': None, 'error': f'capture: {error}'}
                self.last[name] = record
                stream.write(json.dumps(record, ensure_ascii=False) + '\n')

    def attach(self) -> None:
        """Kit 업데이트 이벤트에 poll을 등록한다."""
        import omni.kit.app

        if self._subscription is None:
            stream = omni.kit.app.get_app().get_update_event_stream()
            self._subscription = stream.create_subscription_to_pop(lambda _event: self.poll())

    def close(self) -> None:
        """업데이트 등록을 해제하고 카메라 렌더 결과물을 놓는다(씬을 다시 열 때 오류 방지)."""
        self._subscription = None
        cameras, self._cameras = self._cameras, {}
        for camera in cameras.values():
            destroy = getattr(camera, 'destroy', None)
            if destroy is not None:
                destroy()


def create_isaac_cameras(config: MonitorConfig) -> dict:
    """씬의 카메라 프림을 Isaac Camera 센서로 초기화한다. 프림이 없으면 바로 실패한다."""
    import omni.usd
    from isaacsim.sensors.camera import Camera

    stage = omni.usd.get_context().get_stage()
    cameras = {}
    for name, path in LINE_CAMERAS.items():
        if not stage.GetPrimAtPath(path):
            raise RuntimeError(f'씬에 지게차 카메라가 없습니다: {path}. '
                               'packages 브랜치의 forklift_navigation_review.usda를 여세요.')
        camera = Camera(prim_path=path, resolution=(config.width_px, config.height_px))
        camera.initialize()
        cameras[name] = camera
    # app.update()로 첫 프레임을 기다리지 않는다. 원격 실행에서 Kit 루프에 다시 들어가면
    # asyncio 작업이 깨진다. 첫 몇 주기는 no_frame으로 기록된다.
    return cameras
