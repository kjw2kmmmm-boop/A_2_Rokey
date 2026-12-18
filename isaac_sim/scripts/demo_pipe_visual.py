"""
시연에서 작업장 A/B 스윙 배관을 가짜 시설 상태에 맞춰 화면에서 움직인다 (표시 전용).

왜 필요한가: 시연의 지게차 사이클(forklift_full_cycle)은 실제 주입 제어기 대신 fake_fill_facility 로
배관 연결·접기를 '시간으로만' 흉내 낸다. 그래서 상태는 연결인데 씬 속 배관은 그대로 접혀 보였다.

동작
  - 매 프레임 builtins._forklift_full_cycle.handle.facility 의 A/B 상태를 읽는다 (붙기 전에는 아무것도 안 함).
  - 연결 중이면 접힘 → 연결, 접는 중이면 연결 → 접힘 자세로, 시설과 같은 시각·같은 시간(pipe_motion_sec)에 맞춘다.
    앞 ROTATE_SHARE 동안 90° 회전, 나머지 동안 커플러 하강 (접을 때는 반대 순서).
  - 자세 값은 solvent_warehouse.usda 의 PipePose 변형(Folded/Connected)과 같다.
  - 세션 레이어에만 쓴다 (씬·에셋 파일은 그대로). PipePose 변형 선택은 바꾸지 않는다: 지게차 인터락은
    지금처럼 시설 상태로 판단하고, 이 스크립트가 죽어도 시연 흐름에는 영향이 없다.

실행: start_all.py --forklift 가 2_run_remotely 에서 함께 켠다. 직접: import demo_pipe_visual; demo_pipe_visual.start()
되돌리기: builtins._demo_pipe_visual.stop()
"""
from __future__ import annotations

from dataclasses import dataclass
from math import inf, isfinite

# 작업장 → 스윙 배관 경로 (swing_pipe_motion.SWING_FILL_ROOTS 와 같다)
SWING_FILL_ROOTS = {'A': '/World/IBC/Filling/North_4/SwingFill',
                    'B': '/World/IBC/Filling/South_4/SwingFill'}
FOLDED_DEG = 90.0                                   # PipePose Folded: Swing·Coupler rotateZ
CONNECTED_DEG = {'A': 180.0, 'B': 0.0}              # PipePose Connected: 작업장마다 도는 방향이 다르다
STROKE_X_M, STROKE_Y_M = 0.0, 0.8                   # Coupler xformOp:translate:stroke 의 x, y (변하지 않음)
CONNECTED_STROKE_Z_M = -0.123                       # PipePose Connected: 커플러가 내려간 높이 (m)
ROTATE_SHARE = 0.7                                  # 배관 움직임 시간 중 회전에 쓰는 비율 (나머지는 하강)
WRITE_EPSILON = 1e-4                                # 이보다 작게 바뀌면 다시 쓰지 않는다


@dataclass(frozen=True)
class PipePose:
    """배관 한 작업장의 자세. 각도 °, 높이 m."""

    swing_deg: float
    coupler_deg: float
    stroke_z_m: float


def pipe_progress(connected: bool, moving_until: float, now_sec: float, motion_sec: float) -> float:
    """
    시설 상태 → 배관 진행률 (0 = 접힘, 1 = 연결).

    connected: 움직임이 끝난 뒤의 상태 (fake_fill_facility._Site.connected)
    moving_until: 움직임이 끝나는 시각 (s). 안 움직이면 -inf
    now_sec: 지금 시각 (s, 시설과 같은 시계), motion_sec: 배관 한 번 움직이는 시간 (s, > 0)
    """
    if not isfinite(motion_sec) or motion_sec <= 0.0:
        raise ValueError(f'motion_sec 는 양수여야 합니다: {motion_sec}')
    if moving_until == -inf or moving_until <= now_sec:
        return 1.0 if connected else 0.0
    remaining = min(1.0, max(0.0, (moving_until - now_sec) / motion_sec))
    return 1.0 - remaining if connected else remaining


def pipe_pose(station: str, progress: float) -> PipePose:
    """진행률 → 자세. 앞 ROTATE_SHARE 는 회전, 나머지는 커플러 하강. 접을 때는 같은 길을 거꾸로 간다."""
    if station not in CONNECTED_DEG:
        raise ValueError(f'알 수 없는 작업장: {station}')
    progress = min(1.0, max(0.0, float(progress)))
    turn = min(1.0, progress / ROTATE_SHARE)
    drop = max(0.0, (progress - ROTATE_SHARE) / (1.0 - ROTATE_SHARE))
    angle = FOLDED_DEG + (CONNECTED_DEG[station] - FOLDED_DEG) * turn
    return PipePose(angle, angle, CONNECTED_STROKE_Z_M * drop)


class DemoPipeVisual:
    """매 프레임 시설 상태를 읽어 A/B 배관 자세를 세션 레이어에 쓴다."""

    def __init__(self, stage) -> None:
        """배관 prim 을 찾는다. 없으면 RuntimeError (시연 씬이 아님)."""
        from isaac_common import sim_loop
        self._stage = stage
        self._attrs = {}
        for station, root in SWING_FILL_ROOTS.items():
            swing = stage.GetPrimAtPath(f'{root}/Swing')
            coupler = stage.GetPrimAtPath(f'{root}/Coupler')
            if not swing or not coupler:
                raise RuntimeError(f'{station} 스윙 배관을 찾지 못했습니다 ({root})')
            self._attrs[station] = (swing.GetAttribute('xformOp:rotateZ'),
                                    coupler.GetAttribute('xformOp:rotateZ'),
                                    coupler.GetAttribute('xformOp:translate:stroke'))
        self._last = {}
        self._waiting_logged = False
        self.loop = sim_loop.UpdateLoop(self._on_update, 'demo_pipe_visual').start()
        print('[배관 표시] 시작: 지게차 Task 연결이 붙으면 A/B 배관을 시설 상태대로 움직임')

    @staticmethod
    def _facility():
        import builtins
        cycle = getattr(builtins, '_forklift_full_cycle', None)
        handle = getattr(cycle, 'handle', None) if cycle is not None else None
        return getattr(handle, 'facility', None)

    def _on_update(self, _dt_sec: float) -> None:
        facility = self._facility()
        if facility is None:
            return
        now = facility._clock()            # 시설과 같은 시계 (/clock 시뮬레이션 시각)
        for station, site in facility._sites.items():
            if station not in self._attrs:
                continue
            progress = pipe_progress(site.connected, site.moving_until, now, facility.pipe_motion_sec)
            self._write(station, pipe_pose(station, progress))

    def _write(self, station: str, pose: PipePose) -> None:
        previous = self._last.get(station)
        if previous is not None and all(abs(a - b) < WRITE_EPSILON for a, b in zip(
                (previous.swing_deg, previous.stroke_z_m), (pose.swing_deg, pose.stroke_z_m))):
            return
        from pxr import Gf, Usd
        swing_attr, coupler_attr, stroke_attr = self._attrs[station]
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            swing_attr.Set(float(pose.swing_deg))
            coupler_attr.Set(float(pose.coupler_deg))
            stroke_attr.Set(Gf.Vec3d(STROKE_X_M, STROKE_Y_M, float(pose.stroke_z_m)))
        if previous is None or (previous.swing_deg == FOLDED_DEG) != (pose.swing_deg == FOLDED_DEG):
            print(f'[배관 표시] {station}: 회전 {pose.swing_deg:.0f}°, 커플러 {pose.stroke_z_m * 1000:.0f} mm')
        self._last[station] = pose

    def stop(self) -> None:
        """프레임 구독을 끊는다. 배관은 마지막 자세로 남는다 (세션 레이어)."""
        self.loop.stop()


def start() -> DemoPipeVisual:
    """지금 씬에 붙인다. 전에 켠 것이 있으면 끄고 새로 켠다."""
    import builtins
    import omni.usd
    previous = getattr(builtins, '_demo_pipe_visual', None)
    if previous is not None:
        previous.stop()
    builtins._demo_pipe_visual = DemoPipeVisual(omni.usd.get_context().get_stage())
    return builtins._demo_pipe_visual
