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

누출 감지 가리기
  - 배관이 돌아 내려오는 모습을 CCTV 누출 감지기가 누출로 잡았다 (2026-12-18 108, A 옆 바닥 full-cycle-spill-2).
  - 배관이 접힘 자세가 아닐 때(움직이는 중·연결됨) 와 접힌 뒤 PIPE_MASK_HOLD_SEC 동안 배관 자리를
    /pipe_a/robot_pose, /pipe_b/robot_pose (PoseStamped, map) 로 보낸다. 감지기는 로봇처럼 그 둘레를 가린다
    (반경·높이는 src/solvent/launch/vision.launch.py PIPE_MASK). 안 보내면 감지기는 그 자리를 다시 본다.

충돌 끄기
  - 연결 자세로 내려온 커플러가 탱크 위 밸브 손잡이와 겹쳐 손잡이가 66° 에서 걸렸다 (2026-12-18 108, M01 실패).
  - 움직이는 Swing·Coupler 의 충돌을 세션 레이어에서 끈다 (disable_moving_collision, 재생 전에 부른다).
    재생 중에 바꾸면 PhysX 가 장면을 다시 읽어 다른 물리 핸들이 무효가 된다. 에셋 파일은 그대로.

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
PIPE_MASK_IDS = {'A': 'pipe_a', 'B': 'pipe_b'}      # 누출 감지기 robot_mask id (vision.launch.py PIPE_MASK_IDS)
PIPE_MASK_RADIUS_M = 0.8                            # vision.launch.py PIPE_MASK radius_m 와 같게 둔다
PIPE_MASK_HOLD_SEC = 2.0                            # 접힌 뒤에도 이만큼 더 가린다 (CCTV 화면이 늦게 온다, 시뮬 s)
PIPE_MASK_PERIOD_SEC = 0.1                          # 보내는 주기 (시뮬 s). 감지기는 1 s 넘게 안 오면 안 가린다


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


MOVING_PARTS = ('Swing', 'Coupler')                 # 시설 상태대로 움직이는 배관 부분 (표시 전용)


def disable_moving_collision(stage) -> str:
    """A/B 의 Swing·Coupler 아래 충돌을 세션 레이어에서 끈다. 결과 문장을 돌려준다. 재생 전에 부른다."""
    from pxr import Usd, UsdPhysics
    count = 0
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for root in SWING_FILL_ROOTS.values():
            for part in MOVING_PARTS:
                prim = stage.GetPrimAtPath(f'{root}/{part}')
                if not prim:
                    raise RuntimeError(f'움직이는 배관을 찾지 못했습니다: {root}/{part}')
                for child in Usd.PrimRange(prim):
                    if child.HasAPI(UsdPhysics.CollisionAPI):
                        UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr().Set(False)
                        count += 1
    return f'움직이는 A/B 배관 충돌 {count}개 끔 (세션 레이어, 표시 전용)'


def mask_needed(progress: float, folded_since_sec: float, now_sec: float,
                hold_sec: float = PIPE_MASK_HOLD_SEC) -> bool:
    """
    배관 자리를 누출 감지에서 가려야 하는지.

    progress: 0 = 접힘 (pipe_progress). folded_since_sec: 접힘 자세가 된 시각 (s, 한 번도 안 움직였으면 -inf).
    """
    return progress > 0.0 or now_sec - folded_since_sec <= hold_sec


def mask_circle(ranges: list) -> tuple:
    """배관 움직임 범위 [(min_x, min_y, max_x, max_y), ...] → 가릴 원 (중심 x, 중심 y, 필요한 반경) (m)."""
    min_x = min(r[0] for r in ranges)
    min_y = min(r[1] for r in ranges)
    max_x = max(r[2] for r in ranges)
    max_y = max(r[3] for r in ranges)
    center_x, center_y = (min_x + max_x) / 2.0, (min_y + max_y) / 2.0
    return center_x, center_y, ((max_x - min_x) ** 2 + (max_y - min_y) ** 2) ** 0.5 / 2.0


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
        self._mask_centers = {station: self._measure_mask(station) for station in self._attrs}
        self._folded_since = {station: -inf for station in self._attrs}
        self._last_mask_sec = -inf
        self._node, self._mask_pubs = self._start_ros()
        self.loop = sim_loop.UpdateLoop(self._on_update, 'demo_pipe_visual').start()
        print('[배관 표시] 시작: 지게차 Task 연결이 붙으면 A/B 배관을 시설 상태대로 움직임')

    def _measure_mask(self, station: str) -> tuple:
        """접힘·연결 자세의 Swing·Coupler 범위로 가릴 원 중심을 잰다. 반경이 모자라면 경고한다."""
        from pxr import Usd, UsdGeom
        root = SWING_FILL_ROOTS[station]
        ranges = []
        for progress in (0.0, 1.0):
            self._write(station, pipe_pose(station, progress), quiet=True)
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
            for part in ('Swing', 'Coupler'):
                box = cache.ComputeWorldBound(self._stage.GetPrimAtPath(f'{root}/{part}')).ComputeAlignedRange()
                ranges.append((box.GetMin()[0], box.GetMin()[1], box.GetMax()[0], box.GetMax()[1]))
        self._write(station, pipe_pose(station, 0.0), quiet=True)
        center_x, center_y, need_m = mask_circle(ranges)
        print(f'[배관 표시] {station} 누출 감지 가림 원: 중심 ({center_x:.2f}, {center_y:.2f}) m, '
              f'필요 반경 {need_m:.2f} m (설정 {PIPE_MASK_RADIUS_M} m)')
        if need_m > PIPE_MASK_RADIUS_M:
            print(f'[배관 표시] ⚠ {station} 배관이 가림 반경보다 큼: vision.launch.py PIPE_MASK radius_m 를 늘리세요')
        return center_x, center_y

    @staticmethod
    def _start_ros() -> tuple:
        """배관 자리를 보낼 ROS 노드. 못 만들면 (None, {}) 로 표시만 한다 (가리기 없이 감지기는 그대로 본다)."""
        try:
            import os
            from isaac_common import ros2_bridge
            ros2_bridge.enable_extension()
            import rclpy
            from geometry_msgs.msg import PoseStamped
            from solvent.common.constants import ROBOT_POSE_TOPIC_FORMAT
            if not rclpy.ok():
                rclpy.init()
            node = rclpy.create_node(f'demo_pipe_visual_{os.getpid()}')
            pubs = {station: node.create_publisher(
                PoseStamped, ROBOT_POSE_TOPIC_FORMAT.format(robot_id=robot_id), 10)
                for station, robot_id in PIPE_MASK_IDS.items()}
            return node, pubs
        except Exception as error:  # noqa: B902 - 표시는 계속한다
            print(f'[배관 표시] ⚠ 누출 감지 가리기용 ROS 연결 실패 (배관이 누출로 잡힐 수 있음): {error}')
            return None, {}

    def _publish_masks(self, progress_by_station: dict, now: float) -> None:
        """가려야 하는 배관 자리만 보낸다 (PIPE_MASK_PERIOD_SEC 마다)."""
        if not self._mask_pubs or now - self._last_mask_sec < PIPE_MASK_PERIOD_SEC:
            return
        from geometry_msgs.msg import PoseStamped
        from solvent.common.constants import MAP_FRAME
        self._last_mask_sec = now
        for station, progress in progress_by_station.items():
            if not mask_needed(progress, self._folded_since[station], now):
                continue
            msg = PoseStamped()
            msg.header.frame_id = MAP_FRAME
            msg.header.stamp.sec = int(now)
            msg.header.stamp.nanosec = int((now - int(now)) * 1e9)
            msg.pose.position.x, msg.pose.position.y = self._mask_centers[station]
            msg.pose.orientation.w = 1.0
            self._mask_pubs[station].publish(msg)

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
        progress_by_station = {}
        for station, site in facility._sites.items():
            if station not in self._attrs:
                continue
            progress = pipe_progress(site.connected, site.moving_until, now, facility.pipe_motion_sec)
            if progress > 0.0:
                self._folded_since[station] = inf      # 접힘이 아니다
            elif self._folded_since[station] == inf:
                self._folded_since[station] = now      # 방금 접혔다
            progress_by_station[station] = progress
            self._write(station, pipe_pose(station, progress))
        self._publish_masks(progress_by_station, now)

    def _write(self, station: str, pose: PipePose, quiet: bool = False) -> None:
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
        if not quiet and (previous is None
                          or (previous.swing_deg == FOLDED_DEG) != (pose.swing_deg == FOLDED_DEG)):
            print(f'[배관 표시] {station}: 회전 {pose.swing_deg:.0f}°, 커플러 {pose.stroke_z_m * 1000:.0f} mm')
        self._last[station] = pose

    def stop(self) -> None:
        """프레임 구독을 끊고 ROS 노드를 지운다. 배관은 마지막 자세로 남는다 (세션 레이어)."""
        self.loop.stop()
        if self._node is not None:
            self._node.destroy_node()
            self._node, self._mask_pubs = None, {}


def start() -> DemoPipeVisual:
    """지금 씬에 붙인다. 전에 켠 것이 있으면 끄고 새로 켠다."""
    import builtins
    import omni.usd
    previous = getattr(builtins, '_demo_pipe_visual', None)
    if previous is not None:
        previous.stop()
    builtins._demo_pipe_visual = DemoPipeVisual(omni.usd.get_context().get_stage())
    return builtins._demo_pipe_visual
