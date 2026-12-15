"""지게차 반복 시험: 출발 자세 흔들기, 카메라 이미지 + 정답 좌표 기록, 적재 판정.

Isaac 쪽에서 쓰는 함수(reset_scene, attach_recorder)와 Isaac 없이 시험할 수 있는
순수 함수(sample_trials, pallet_box_excess, yaw_from_rotation)를 함께 둔다.
반복 실행 순서는 forklift_trial_runner.py가 맡는다.

기록 폴더 구조(한 회차):
    <run_dir>/frames/<sim_ms>_<camera>.png   카메라 이미지
    <run_dir>/meta.jsonl                      한 줄 = 한 기록 시점의 정답 좌표와 이미지 이름
    <run_dir>/summary.json                    최종 자세, 적재 판정
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from math import atan2, cos, radians, sin
from pathlib import Path
import random
from typing import Optional

import numpy as np

FORKLIFT_PATH = '/World/Forklift'
# 팀 씬 지게차 기본 출발 자세(forklift_navigation_review.usda).
BASE_START_XY_M = (3.1, 3.5)
BASE_START_YAW_DEG = -90.0
# 장착 카메라 3대. 이동선·경계선은 상부·후방, 팔레트 정렬은 하부 카메라로 본다.
RECORD_CAMERAS = {
    'upper_front': '/World/Forklift/body/UpperFrontCamera',
    'rear': '/World/Forklift/body/RearCamera',
    'lower_front': '/World/Forklift/lift/LowerFrontCamera',
}
# 바닥 연회색 실선(적재 위치)의 바깥 경계. 팔레트(1.2 × 1.0 m) 가장자리가 이 안에 있어야 한다.
PALLET_SIZE_M = (1.2, 1.0)
LOAD_BOX_HALF_M = (0.623, 0.523)


@dataclass(frozen=True)
class TrialSpec:
    """한 회차의 이름과 기본 출발 자세 대비 흔든 값(m, deg), 재현용 시드."""

    name: str
    dx_m: float
    dy_m: float
    dyaw_deg: float
    seed: Optional[int]


def sample_trials(*, baseline: int = 2, randomized: int = 8, seed: int = 20261213,
                  max_xy_m: float = 0.10, max_yaw_deg: float = 3.0) -> list[TrialSpec]:
    """기준 회차(흔들지 않음)와 균등 분포로 흔든 회차 목록을 만든다."""
    if baseline < 0 or randomized < 0 or not 0 <= max_xy_m <= 0.3 or not 0 <= max_yaw_deg <= 10:
        raise ValueError('반복 횟수 또는 흔들기 범위가 잘못됐습니다.')
    trials = [TrialSpec(f'base_{index + 1:02d}', 0., 0., 0., None) for index in range(baseline)]
    for index in range(randomized):
        trial_seed = seed + index
        rng = random.Random(trial_seed)
        trials.append(TrialSpec(
            f'rand_{index + 1:02d}', round(rng.uniform(-max_xy_m, max_xy_m), 4),
            round(rng.uniform(-max_xy_m, max_xy_m), 4),
            round(rng.uniform(-max_yaw_deg, max_yaw_deg), 3), trial_seed))
    return trials


def yaw_from_rotation(matrix) -> float:
    """월드 회전행렬(행 우선, 로컬 X축 = 첫 행)에서 로컬 X축의 yaw(rad)를 구한다."""
    return atan2(float(matrix[0][1]), float(matrix[0][0]))


def pallet_box_excess(center_xy, yaw_rad: float, box_center_xy, *,
                      size_m=PALLET_SIZE_M, box_half_m=LOAD_BOX_HALF_M) -> float:
    """팔레트 네 모서리가 적재 상자 밖으로 나간 최대 거리(m). 0이면 안에 있다.

    팔레트 긴 변(1.2 m)은 칸의 x축 방향, 짧은 변(1.0 m)은 y축 방향으로 놓인다고 본다.
    """
    half_x, half_y = size_m[0] / 2., size_m[1] / 2.
    c, s = cos(yaw_rad), sin(yaw_rad)
    worst = 0.
    for lx, ly in ((half_x, half_y), (half_x, -half_y), (-half_x, half_y), (-half_x, -half_y)):
        x = center_xy[0] + c * lx - s * ly - box_center_xy[0]
        y = center_xy[1] + s * lx + c * ly - box_center_xy[1]
        worst = max(worst, abs(x) - box_half_m[0], abs(y) - box_half_m[1])
    return max(0., worst)


def wrap_deg(angle_deg: float) -> float:
    """각도를 (-180, 180]으로 접는다."""
    return (angle_deg + 180.) % 360. - 180.


# ---------- Isaac 쪽 ----------

def reset_scene(scene_path: str, spec: TrialSpec) -> str:
    """씬을 다시 열고 지게차 출발 자세를 세션 레이어에서만 바꾼다. 저장하지 않는다."""
    import omni.timeline
    import omni.usd
    from pxr import Gf, Usd

    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    context = omni.usd.get_context()
    if not context.open_stage(scene_path):
        raise RuntimeError(f'씬을 열지 못했습니다: {scene_path}')
    stage = context.get_stage()
    prim = stage.GetPrimAtPath(FORKLIFT_PATH)
    if not prim or not prim.GetChild('body'):
        raise RuntimeError('지게차가 로드되지 않았습니다(인터넷 연결 확인).')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(
            BASE_START_XY_M[0] + spec.dx_m, BASE_START_XY_M[1] + spec.dy_m, 0.03))
        prim.GetAttribute('xformOp:rotateZ').Set(float(BASE_START_YAW_DEG + spec.dyaw_deg))
    return f'{spec.name}: start=({BASE_START_XY_M[0] + spec.dx_m:.3f}, ' \
           f'{BASE_START_XY_M[1] + spec.dy_m:.3f}) yaw={BASE_START_YAW_DEG + spec.dyaw_deg:.2f}'


class TrialRecorder:
    """일정 주기와 단계가 바뀔 때마다 카메라 이미지와 정답 좌표를 저장한다."""

    def __init__(self, drive, run_dir: Path, spec: TrialSpec, *, period_sec: float = 1.0,
                 width_px: int = 640, height_px: int = 360) -> None:
        """Isaac 카메라를 만들고 기록 폴더를 준비한다.

        영상 비율은 씬 카메라의 조리개 비율(24 : 13.5 = 16 : 9)과 맞춘다. 다르면 Isaac이
        카메라 프림의 세로 조리개를 바꿔 화각이 달라진다.
        """
        import omni.timeline
        import omni.usd
        from isaacsim.sensors.camera import Camera

        self._drive, self._spec = drive, spec
        self._timeline = omni.timeline.get_timeline_interface()
        self._stage = omni.usd.get_context().get_stage()
        self.run_dir = Path(run_dir)
        (self.run_dir / 'frames').mkdir(parents=True, exist_ok=True)
        self._period = period_sec
        self._next = float('-inf')
        self._last_step = None
        self._cameras = {}
        for name, path in RECORD_CAMERAS.items():
            camera = Camera(prim_path=path, resolution=(width_px, height_px))
            camera.initialize()
            self._cameras[name] = camera
        # 여기서 app.update()를 부르지 않는다. 원격 실행은 Kit 이벤트 루프 안에서 돌기 때문에
        # 다시 들어가면 asyncio 작업(지게차 단계 포함)이 깨진다. 첫 프레임은 poll에서 받는다.
        self._tank = self._stage.GetPrimAtPath('/World/IBC/Storage/North_1')
        self._body = self._stage.GetPrimAtPath(FORKLIFT_PATH + '/body')
        self._subscription = None
        (self.run_dir / 'spec.json').write_text(json.dumps(asdict(spec)))

    def truth(self) -> dict:
        """지게차·IBC·포크의 정답 좌표(isaac_usd_world, m·deg)."""
        from pxr import UsdGeom

        cache = UsdGeom.XformCache()
        body = cache.GetLocalToWorldTransform(self._body)
        tank = cache.GetLocalToWorldTransform(self._tank)
        body_xy = body.ExtractTranslation()
        # 저작된 지게차는 로컬 -X가 정면이다.
        heading = np.degrees(yaw_from_rotation(body.ExtractRotationMatrix())) + 180.
        tank_xyz = tank.ExtractTranslation()
        cycle = self._drive.trial.cycle
        fork = cycle.art.get_joint_positions()
        return {
            'forklift_xy_m': [round(body_xy[0], 4), round(body_xy[1], 4)],
            'forklift_heading_deg': round(wrap_deg(heading), 3),
            'tank_xyz_m': [round(tank_xyz[i], 4) for i in range(3)],
            'tank_yaw_deg': round(wrap_deg(np.degrees(yaw_from_rotation(
                tank.ExtractRotationMatrix()))), 3),
            'fork_m': None if fork is None else round(float(fork[cycle.lift[0]]), 4),
        }

    def poll(self) -> None:
        """주기가 되거나 단계가 바뀌면 한 번 기록한다."""
        from PIL import Image

        now = float(self._timeline.get_current_time())
        step = self._drive.step()
        if now < self._next and step == self._last_step:
            return
        self._next, self._last_step = now + self._period, step
        row = {'sim_time_s': round(now, 3), 'step': step, 'images': {}, 'error': None}
        try:
            row.update(self.truth())
        except (RuntimeError, TypeError, ValueError, AttributeError) as error:
            row['error'] = f'truth: {error}'
        stamp = f'{int(round(now * 1000)):07d}'
        for name, camera in self._cameras.items():
            try:
                rgba = camera.get_rgba()
                if rgba is None or getattr(rgba, 'size', 0) == 0:
                    continue
                file_name = f'{stamp}_{name}.png'
                Image.fromarray(np.asarray(rgba)[:, :, :3].astype(np.uint8)).save(
                    self.run_dir / 'frames' / file_name)
                row['images'][name] = file_name
            except Exception as error:  # noqa: B902 - 업데이트 콜백이 매 프레임 예외를 내지 않게 기록만 한다.
                row.setdefault('camera_errors', {})[name] = f'{type(error).__name__}: {error}'
        with (self.run_dir / 'meta.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(row, ensure_ascii=False) + '\n')

    def attach(self) -> None:
        """Kit 업데이트 이벤트에 poll을 등록한다."""
        import omni.kit.app

        stream = omni.kit.app.get_app().get_update_event_stream()
        self._subscription = stream.create_subscription_to_pop(lambda _event: self.poll())

    def close(self) -> None:
        """기록을 멈추고 카메라 렌더 결과물을 해제한다.

        해제하지 않고 씬을 다시 열면 옛 렌더 결과물이 매 프레임 오류를 내고, 그 부하로
        다음 회차의 관측이 끊긴다(2026-12-13 base_02 실패 원인).
        """
        self._subscription = None
        cameras, self._cameras = self._cameras, {}
        for camera in cameras.values():
            try:
                camera.destroy()
            except Exception as error:  # noqa: B902 - 해제 실패가 다른 카메라 해제를 막지 않게 한다.
                print(f'[trial] 카메라 해제 실패: {error}')

    def finish(self, status: str) -> dict:
        """기록을 멈추고 최종 자세와 A 적재 판정을 summary.json에 쓴다."""
        self._subscription = None
        truth = self.truth()
        tank_xy = truth['tank_xyz_m'][:2]
        excess = pallet_box_excess(tank_xy, radians(truth['tank_yaw_deg']), (10.4, 6.0))
        summary = {'spec': asdict(self._spec), 'status': status, 'final': truth,
                   'a_offset_m': [round(tank_xy[0] - 10.4, 4), round(tank_xy[1] - 6.0, 4)],
                   'a_box_excess_m': round(excess, 4), 'load_in_box': excess == 0.}
        (self.run_dir / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False))
        self.close()
        return summary


def attach_recorder(drive, run_dir: str, spec: TrialSpec, **options) -> TrialRecorder:
    """실행 중인 최종 주행 핸들에 기록기를 붙인다."""
    recorder = TrialRecorder(drive, Path(run_dir), spec, **options)
    recorder.attach()
    return recorder
