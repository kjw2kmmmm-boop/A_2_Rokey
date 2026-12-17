"""
[세로 청소] main(1차 통합, 4f73d61 기준) 의 청소 연결을 그대로 옮긴 사본. 도구 하나를 위에서 잡아 세워 닦는다.

기본은 두 도구 방식(leak_clean_bridge.py)이다. 이 파일은 start_all.py --clean-tool vertical 로 고를 때만 쓴다.
두 파일은 같은 토픽(/sim/clean_command, /sim/clean_state)과 builtins._leak_clean_bridge 를 쓰므로 하나만 켠다.
세로 청소를 쓸 때는 two_tool_clean.prepare() 로 두 도구를 달지 않는다 (2_run_remotely.py 가 고른다).
아래는 main 의 원래 설명이다.
arm_control 의 청소 요청을 받아 실제로 도구를 집어 닦고 거치대에 돌려놓는다 (Isaac Sim 5.x).

집기·닦기·반납 동작은 팀의 spill_response.make_cleaner (spill_physical_clean / spill_physical_plan) 를 그대로 쓴다.
이동·손목 확인은 leak_response 쪽이 하므로 spill_response.start() 는 같이 실행하지 않는다 (같은 로봇에 명령이 겹친다).

실행 (leak_scenario.py 를 먼저 실행한 상태에서)
    Window → Script Editor → 이 파일 열기 → Run

토픽 (std_msgs/String JSON. Isaac 의 Python 은 solvent_interfaces 를 못 읽는다)
    구독 /sim/clean_command {id, action: start | cancel, area, start_q}   ← arm_control_node
         area: 헤드 가운데가 지나갈 범위 [x_min, y_min, x_max, y_max] (base_link, m), start_q: 지금 팔 관절 6개 (rad)
         작업 중에는 같은 id 의 start 를 계속 보내야 한다 (끊기면 멈춘다)
    발행 /sim/clean_state   {id, stage, progress, message, safe_to_move}

로봇에는 처음부터 청소기 모형(clean_tool_preview.py)이 보이고, 도구를 붙일 때 진짜로 바뀐다.
순서: 차체 고정 → 경로 계산(별도 스레드) → 잠깐 일시정지하고 도구·그리퍼 붙이기 → 동작 → 반납 확인 → 차체 풀기

안전
  - 동작 중에는 차체를 월드에 고정한다. 도구가 거치대에 잠긴 것을 확인해야 푼다
  - 명령이 COMMAND_TIMEOUT_SEC 동안 끊기거나 취소되면 그 자세에서 멈춘다
  - 동작 도중 멈추면 도구를 들고 있을 수 있어 safe_to_move=false 로 남는다 → 차체는 고정된 채, 팔도 새 일을 받지 않는다.
    씬을 새로 열어야 풀린다

주의: 에셋 그리퍼를 숨기고 청소용 그리퍼를 단다. 청소한 뒤에는 밸브 잠그기가 안 될 수 있으니 씬을 새로 연다.
씬 파일에 저장(Ctrl+S)하지 않는다.
"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import json
import math
import os
import sys
import time
from types import SimpleNamespace
from typing import Sequence


def _add_isaac_scripts_to_path() -> None:
    """isaac_common 이 있는 isaac_sim/scripts 를 sys.path 에 넣는다 (Script Editor 는 __file__ 이 없을 수 있다)."""
    candidates = []
    try:
        candidates.append(os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    candidates += [os.environ.get('ISAAC_SCRIPTS_DIR', ''), os.getcwd(),
                   '~/a2_merge/isaac_sim/scripts', '~/project3/A_2_Rokey/isaac_sim/scripts',
                   '~/A_2_Rokey/isaac_sim/scripts']
    for folder in (os.path.expanduser(c) for c in candidates if c):
        if os.path.isfile(os.path.join(folder, 'isaac_common', '__init__.py')):
            if folder not in sys.path:
                sys.path.insert(0, folder)
            return
    raise RuntimeError('isaac_common 폴더를 찾지 못했습니다. ISAAC_SCRIPTS_DIR 환경변수에 '
                       'isaac_sim/scripts 경로를 넣거나 sys.path 에 직접 추가하세요')


_add_isaac_scripts_to_path()

import numpy as np  # noqa: E402,I100

COMMAND_TOPIC = '/sim/clean_command'         # solvent/common/constants.py SIM_CLEAN_* 와 같다
STATE_TOPIC = '/sim/clean_state'
NOTHING_TO_CLEAN = '닦을 누출이 없음'          # solvent/common/constants.py 와 같다
BASE_LOCK_PATH = '/World/LeakCleanBaseLock'
PUBLISH_PERIOD_SEC = 0.2                      # 실제 시간
COMMAND_TIMEOUT_SEC = 3.0                     # 실제 시간. 이만큼 명령이 끊기면 멈춘다
PAUSE_TIMEOUT_SEC = 3.0
MAX_MESSAGES_PER_FRAME = 10
MIN_HOSE_SAMPLES = 150
HOME_Q = (0.0, -1.571, 2.007, 0.0, 1.309, 0.0)   # amr_control.yaml home_joints_rad. 청소 전 호스 모양에만 쓴다
# 팔을 뻗으면 제 무게로 헤드가 5~10 mm 처진다 (joint_2 강성 100 N·m/deg 로 계산). 청소 경로의 바닥 여유가 10 mm 라
# 헤드가 바닥에 끌려 손안에서 기울고 거치대에 못 들어갔다. 경로를 그만큼 높게 계산한다
SAG_MARGIN_M = 0.010
# 도구를 옮기고 닦는 속도 (팀 기본값 0.10, 0.3, 0.6 의 약 1.5배)
TOOL_SPEED_MPS, TOOL_ACCEL_MPS2, JOINT_SPEED_RAD_S = 0.15, 0.45, 0.9
HOSE_PERIOD_SEC = 0.2                         # 시뮬레이션 시간. 호스는 보이기용이라 매 프레임(계산 약 4 ms + 도형 55개) 그리지 않는다
DOCK_WAIT_SEC = 0.4                           # 반납 자세가 될 때까지 손을 펴지 않고 기다리는 시간 (펴는 데 1.0, 구간 1.5초)
DRIVE_CONTROLLER_PATH = '/ROS2/ridgeback_drive/ArticulationController'    # 차체를 움직이는 노드 (로봇 에셋)
RECONNECT_WAIT_SEC = 2.0                      # 실제 시간. 새 ROS 노드가 노트북과 연결될 시간
RECONNECT_TOL_RAD = 0.10                      # 되살린 관절 값이 경로 끝과 이 안이어야 한다 (팔 처짐 포함)
INSERT_SEGMENT, RELEASE_SEGMENT = '걸이에 넣기', '놓기'     # spill_physical_plan 의 구간 이름

IDLE, PLANNING, PREPARING, CLEANING = 'IDLE', 'PLANNING', 'PREPARING', 'CLEANING'
DONE, FAILED = 'DONE', 'FAILED'
BUSY = (PLANNING, PREPARING, CLEANING)


def parse_start(data: dict) -> tuple:
    """Start 명령 → (area 4개, start_q 6개). 잘못되면 ValueError."""
    area = [float(v) for v in data['area']]
    start_q = [float(v) for v in data['start_q']]
    if len(area) != 4 or len(start_q) != 6 or not all(map(math.isfinite, area + start_q)):
        raise ValueError(f'area 4개, start_q 6개의 숫자가 필요합니다: {data}')
    if area[0] >= area[2] or area[1] >= area[3]:
        raise ValueError(f'area 는 최소값이 최대값보다 작아야 합니다: {area}')
    return area, start_q


def make_plan(plan_lib, model, params, start_q) -> tuple:
    """경로와 검사 결과 (plan, 간격 검사, 호스 검사). 부딪히면 RuntimeError. USD 를 쓰지 않아 다른 스레드에서 돌린다."""
    plan = plan_lib.plan_cleaning(model, params, start_q=np.asarray(start_q, float))
    gap = plan_lib.clearance_report(model, plan, params)
    if min(gap['deck_clearance_m'], gap['floor_clearance_m']) < 0.0:
        raise RuntimeError(f'청소 경로가 몸체나 바닥에 닿습니다: {gap}')
    hose = plan_lib.hose_report(model, plan, params, samples=MIN_HOSE_SAMPLES)
    return plan, gap, hose


@contextmanager
def use_ready_plan(plan_lib, plan, gap: dict, hose: dict):
    """
    이 블록 안에서는 경로·검사를 다시 계산하지 않고 미리 구한 값을 쓴다.

    make_cleaner 는 같은 계산을 화면 스레드에서 여러 번 해서 Isaac 이 수십 초 멈춘다.
    """
    names = {'plan_cleaning': lambda *_args, **_kwargs: plan,
             'clearance_report': lambda *_args, **_kwargs: dict(gap),
             'hose_report': lambda *_args, **_kwargs: dict(hose)}
    saved = {name: getattr(plan_lib, name) for name in names}
    try:
        for name, function in names.items():
            setattr(plan_lib, name, function)
        yield
    finally:
        for name, function in saved.items():
            setattr(plan_lib, name, function)


def slow_hose(cleaner) -> None:
    """호스를 HOSE_PERIOD_SEC 마다만 다시 그리게 한다."""
    draw, waited = cleaner._update_hose, [HOSE_PERIOD_SEC]

    def update(q, tool, dt_sec: float) -> None:
        waited[0] += dt_sec
        if waited[0] >= HOSE_PERIOD_SEC:
            draw(q, tool, waited[0])
            waited[0] = 0.0

    cleaner._update_hose = update


def guard_tool(cleaner, response) -> None:
    """
    잡은 도구를 손에 고정하고, 기울었으면 거치대에 밀어 넣지 않고, 제자리에 들어간 것을 확인해 잠근 뒤에만 손을 편다.

    손가락 마찰만으로 들면 아무 데도 안 닿아도 손목이 도는 동안 17° 까지 기울어 거치대에 안 들어갔다 (2026-12-14
    Isaac). 그래서 마찰로 잡힌 것을 확인한 다음 고정 관절로 묶고, 거치대에 잠근 뒤 푼다.
    spill_physical_clean 은 손잡이 위치만 보고 기울기는 안 보며, 손을 편 다음에 반납 자세를 확인한다.
    """
    drive = cleaner._drive_fingers
    state = {'segment': None, 'waited': 0.0}

    def tilt_rad() -> float:
        return math.acos(max(-1.0, min(1.0, float(cleaner._tool_in_base()[2, 2]))))

    def enter(segment: str) -> None:
        state['segment'] = segment
        if not cleaner.held:
            return
        if not cleaner.grasp.attached:
            cleaner.grasp.attach(cleaner._body_world(cleaner.palm_path),
                                 cleaner._body_world(cleaner.tool_path))
            print('[청소 연결] 잡힌 도구를 손에 고정')
        tilt = tilt_rad()
        text = (f'도구 기울기 {math.degrees(tilt):.1f}°, '
                f'손잡이 어긋남 {cleaner._block_offset_m() * 1000:.1f} mm')
        print(f'[청소 연결] {segment} 시작: {text}')
        if segment == INSERT_SEGMENT and tilt > response.DOCK_ANGLE_TOLERANCE_RAD:
            cleaner._fail(f'도구가 손안에서 기울어 거치대에 넣지 않음 ({text})')

    def dock(dt_sec: float) -> None:
        actual, rest = cleaner._tool_in_base(), cleaner.plan.tool_rest
        if response.dock_pose_matches(actual, rest, cleaner.params.holster.tray_margin_m):
            cleaner._lock_dock(actual)
            cleaner.grasp.release()
            cleaner.held = False
            print('[청소 연결] 도구를 거치대에 잠금. 손을 폄')
            return
        state['waited'] += dt_sec
        if state['waited'] > DOCK_WAIT_SEC:
            distance = float(np.linalg.norm(actual[:3, 3] - rest[:3, 3]))
            cleaner._fail(f'도구가 거치대에 덜 들어감 (위치 차이 {distance * 1000:.0f} mm, '
                          f'기울기 {math.degrees(tilt_rad()):.1f}°). 손을 펴지 않음')

    def update(closed: bool, dt_sec: float) -> None:
        if cleaner.segment_name != state['segment']:
            enter(cleaner.segment_name)
        if cleaner.segment_name == RELEASE_SEGMENT and cleaner.held and not cleaner.failed:
            dock(dt_sec)
        drive(closed or cleaner.held, dt_sec)

    cleaner._drive_fingers = update


def renew_robot_handles(arm_sim):
    """
    ROS 와 로봇 사이 연결을 새로 만들고, 관절을 읽을 수 있는 손잡이(SingleArticulation)를 돌려준다.

    진짜 도구를 붙일 때 물리 물체가 바뀌어 Isaac 의 simulation view 가 무효가 된다. 그러면 팔·차체 명령이 먹지 않고
    /m0609/joint_states 는 옛날 값만 되풀이한다 (2026-12-14 Isaac). Stop/Play 로도 풀리지만 위치와 시계가 처음으로 간다.
    arm_sim: valve_sim_setup 이 만든 객체 (팔 그래프를 만든다)
    """
    import omni.graph.core as og
    import omni.physics.tensors
    from isaacsim.core.nodes.ogn.OgnIsaacArticulationControllerDatabase import (
        OgnIsaacArticulationControllerDatabase)
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.utils.stage import get_current_stage_id
    view = omni.physics.tensors.create_simulation_view(
        SimulationManager.get_backend(), stage_id=get_current_stage_id())
    view.set_subspace_roots('/')
    SimulationManager._physics_sim_view = view      # 공개 함수가 없다 (Isaac 5.1). 새 손잡이가 이것을 쓴다
    arm_sim._make_arm_graph()                       # 팔 명령·관절 상태 노드를 지우고 새로 만든다
    drive = og.get_node_by_path(DRIVE_CONTROLLER_PATH)
    if drive is None or not drive.is_valid():
        raise RuntimeError(f'차체 제어 노드가 없습니다: {DRIVE_CONTROLLER_PATH}')
    state = OgnIsaacArticulationControllerDatabase.per_instance_internal_state(drive)
    state.controller_handle, state.joint_picked, state.initialized = None, False, False
    robot = SingleArticulation(arm_sim._robot_path(), reset_xform_properties=False)
    robot.initialize()
    return robot


def joint_error_rad(robot, goal_q: Sequence[float]) -> float:
    """되살린 손잡이로 읽은 팔 관절과 goal_q (rad 6개) 의 가장 큰 차이. 못 읽으면 무한대."""
    values = robot.get_joint_positions()
    if values is None:
        return math.inf
    measured = [float(values[robot.get_dof_index(f'joint_{i}')]) for i in range(1, 7)]
    error = max(abs(a - float(b)) for a, b in zip(measured, goal_q))
    return error if math.isfinite(error) else math.inf


class CleanBridge:
    """청소 요청 한 건씩 실행한다."""

    def __init__(self, stage, scenario):
        """scenario: 실행 중인 leak_scenario.LeakScenario (누출 모양을 갖고 있다)."""
        from isaac_common import sim_loop
        import spill_physical_clean
        import spill_response
        self.stage, self.scenario = stage, scenario
        self.demo, self.response = spill_physical_clean, spill_response
        self.job_id, self.stage_name, self.message = None, IDLE, ''
        self.progress = 0.0
        self.area, self.start_q = [], []
        self.cleaner, self.future, self.ready = None, None, None
        self.fail_reason = ''
        self.cleaned = False                  # 이 씬에서 청소를 한 번이라도 끝냈는지
        self.robot, self.renewed_sec = None, 0.0      # 청소 뒤 되살린 로봇 손잡이
        self.heard_sec = self.published_sec = self.paused_sec = 0.0
        # 잠금이 남아 있으면 지난 작업이 도중에 멈춘 씬이다
        self.safe_to_move = not stage.GetPrimAtPath(BASE_LOCK_PATH).IsValid()
        if not self.safe_to_move:
            print('[청소 연결] ⚠ 지난 청소가 도중에 멈춘 씬입니다. 씬을 새로 여세요')
        self.model, self.base_path = self._read_robot()
        self._show_preview()
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.node, self.publisher = self._start_ros()
        scenario.external_cleaner = True
        # 일시정지 중에도 상태를 보내고 순서를 이어가야 한다
        self.loop = sim_loop.UpdateLoop(self._on_update, 'leak_clean_bridge',
                                        only_while_playing=False).start()
        print(f'[청소 연결] 준비 완료. 차체 {self.base_path}')

    def stop(self) -> None:
        """진행 중인 동작을 멈추고 ROS 노드를 끈다. 도구를 들고 있으면 차체 고정은 남긴다."""
        if self.stage_name in BUSY:
            self._fail('연결 스크립트를 끔')
        self.loop.stop()
        self.scenario.external_cleaner = False
        self.worker.shutdown(wait=False)
        self.node.destroy_node()
        self._hide_preview()

    # ── 로봇 ─────────────────────────────────────────────
    def _read_robot(self) -> tuple:
        """씬에서 읽은 (팔 모델, 차체 강체 경로). CleanFloorDemo 생성자와 같은 방법으로 만든다."""
        from pxr import UsdPhysics
        demo, plan_lib = self.demo, self.demo.plan_lib
        root = self.stage.GetPrimAtPath(demo.ROBOT_ROOT)
        if not root.IsValid():
            raise RuntimeError(f'{demo.ROBOT_ROOT} 가 없습니다. 마스터 로봇이 있는 씬인지 확인하세요')
        names = [f'joint_{i}' for i in range(1, 7)]
        prims = demo.arts.require_joints(root, names, UsdPhysics.RevoluteJoint)
        infos = [demo.arts.revolute_joint_info(prims[name]) for name in names]
        frames = [plan_lib.JointFrame(name, i['pos0'], i['rot0_wxyz'], i['pos1'], i['rot1_wxyz'],
                                      i['axis'], i['lower_deg'], i['upper_deg'])
                  for name, i in zip(names, infos)]
        mount, base_path = demo.CleanFloorDemo._mount(
            SimpleNamespace(arm_base_path=infos[0]['body0']), root)
        tcp = plan_lib.make_pose((0.0, 0.0, self._params().tcp_offset_m))
        return plan_lib.ArmModel(mount, frames, tcp_pose=tcp), base_path

    def _params(self):
        plan_lib = self.demo.plan_lib
        return plan_lib.CleanParams(
            holster=plan_lib.HolsterGeometry(center_xy_m=self.response.DOCK_CENTER_XY_M),
            cart_speed_mps=TOOL_SPEED_MPS, max_cart_accel_mps2=TOOL_ACCEL_MPS2,
            joint_speed_rad_s=JOINT_SPEED_RAD_S)

    def _base_world(self) -> np.ndarray:
        return self.demo.CleanFloorDemo._body_world(SimpleNamespace(stage=self.stage),
                                                    self.base_path)

    def _show_preview(self) -> None:
        """청소 전에도 로봇에 청소기가 보이게 한다. 보이기용이라 실패해도 청소 연결은 계속한다."""
        import clean_tool_preview
        if self.stage.GetPrimAtPath(f'{self.demo.DEMO_ROOT}/LiquidVacuum').IsValid():
            return                                        # 지난 청소의 진짜 도구가 달려 있다
        try:
            clean_tool_preview.show(self.stage, self.base_path, self.demo, self.response,
                                    self.model, self._params(), HOME_Q)
        except Exception as error:  # noqa: B902 - 모형 때문에 청소를 못 하게 되면 안 된다
            self._hide_preview()
            print(f'[청소 연결] ⚠ 청소기 모형을 달지 못함: {type(error).__name__}: {error}')

    def _hide_preview(self) -> None:
        import clean_tool_preview
        clean_tool_preview.hide(self.stage, self.base_path)

    def _lock_base(self) -> None:
        """차체를 지금 자리에 고정한다 (팔을 뻗을 때 밀리면 닦는 자리가 어긋난다)."""
        from pxr import Gf, UsdPhysics
        pose = self._base_world()
        w, x, y, z = (float(v) for v in self.demo.phys.rot_to_quat_wxyz(pose[:3, :3]))
        joint = UsdPhysics.FixedJoint.Define(self.stage, BASE_LOCK_PATH)
        joint.CreateBody1Rel().SetTargets([self.base_path])          # body0 이 없으면 월드
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pose[:3, 3]]))
        joint.CreateLocalRot0Attr().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
        joint.CreateExcludeFromArticulationAttr().Set(True)
        joint.CreateJointEnabledAttr().Set(True)

    def _unlock_base(self) -> None:
        self.demo.usd.remove_prim_if_exists(self.stage, BASE_LOCK_PATH)

    # ── ROS ──────────────────────────────────────────────
    def _start_ros(self) -> tuple:
        from isaac_common import ros2_bridge
        ros2_bridge.enable_extension()
        import rclpy
        from std_msgs.msg import String
        self._rclpy, self._string = rclpy, String
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node(f'leak_clean_sim_{os.getpid()}')
        node.create_subscription(String, COMMAND_TOPIC, self._on_command, 10)
        return node, node.create_publisher(String, STATE_TOPIC, 10)

    def _on_command(self, message) -> None:
        try:
            data = json.loads(message.data)
            job_id, action = str(data['id']), data['action']
            if action == 'cancel':
                if job_id == self.job_id and self.stage_name in BUSY:
                    self._fail('취소됨')
                return
            if action != 'start':
                raise ValueError(f'모르는 요청: {action}')
            if job_id == self.job_id:
                self.heard_sec = time.monotonic()
                return
            if self.stage_name in BUSY:
                print(f'[청소 연결] 작업 중이라 무시: {job_id}')
                return
            area, start_q = parse_start(data)
            points = data.get('waypoints')
            if points is not None:
                points = tuple(tuple(float(v) for v in p) for p in points)
                if not points or any(len(p) != 2 or not all(map(math.isfinite, p)) for p in points):
                    raise ValueError('invalid grid waypoints')
        except (KeyError, TypeError, ValueError) as error:
            print(f'[청소 연결] 잘못된 요청: {type(error).__name__}: {error}')
            return
        self._start_job(job_id, area, start_q, points)

    def _publish(self) -> None:
        state = {'id': self.job_id, 'stage': self.stage_name, 'progress': round(self.progress, 3),
                 'message': self.message, 'safe_to_move': self.safe_to_move}
        self.publisher.publish(self._string(data=json.dumps(state, ensure_ascii=False)))
        self.published_sec = time.monotonic()

    # ── 순서 ─────────────────────────────────────────────
    def _go(self, stage_name: str, message: str = '') -> None:
        self.stage_name, self.message = stage_name, message
        print(f'[청소 연결] {self.job_id}: {stage_name} {message}')
        self._publish()

    def _start_job(self, job_id: str, area: list, start_q: list, points=None) -> None:
        self.job_id, self.progress, self.fail_reason = job_id, 0.0, ''
        self.robot = None
        self.heard_sec = time.monotonic()
        self.area, self.start_q = area, start_q
        if not self.safe_to_move:
            self._go(FAILED, '지난 청소가 도중에 멈췄습니다. 씬을 새로 여세요')
            return
        if self.scenario.controller is None and self.cleaned:
            self.progress = 1.0
            self._go(DONE, f'{NOTHING_TO_CLEAN} (이미 다 닦임)')
            return
        if self.scenario.controller is None:
            self._go(FAILED, '씬에 누출이 없습니다')
            return
        import omni.timeline
        if not omni.timeline.get_timeline_interface().is_playing():
            self._go(FAILED, '시뮬레이션이 멈춰 있습니다 (Play 를 누르세요)')
            return
        self._lock_base()
        params = self._params()
        params.area_x_m, params.area_y_m = (area[0], area[2]), (area[1], area[3])
        params.grid_waypoints = points
        # 실제 높이 검사는 spill_response 가 진짜 바닥 높이로 다시 한다
        params.floor_z_m = SAG_MARGIN_M + float(
            self.scenario.controller.floor.z - self._base_world()[2, 3])
        self.future = self.worker.submit(make_plan, self.demo.plan_lib, self.model, params, start_q)
        self._go(PLANNING)

    def _fail(self, reason: str) -> None:
        """멈추고 실패로 끝낸다. 동작을 시작한 뒤면 도구 상태를 믿을 수 없어 차체를 풀지 않는다."""
        moving = self.stage_name == CLEANING
        if self.cleaner is not None and moving:
            self.cleaner.stop()
        if moving:
            self.safe_to_move = False
            reason += ' (차체 고정을 유지합니다. 씬을 새로 여세요)'
        elif self.safe_to_move:
            self._unlock_base()
        self.future = None
        self._resume()
        self._go(FAILED, reason)

    def _on_update(self, _dt_sec: float) -> None:
        # 한 프레임에 하나씩 받으면 밀린 명령 때문에 취소가 늦어진다
        for _ in range(MAX_MESSAGES_PER_FRAME):
            self._rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.stage_name in BUSY:
            try:
                if time.monotonic() - self.heard_sec > COMMAND_TIMEOUT_SEC:
                    raise RuntimeError(f'arm_control 명령이 {COMMAND_TIMEOUT_SEC:.0f}초 끊김')
                self._step()
            except Exception as error:  # noqa: B902 - 이 루프가 죽으면 동작을 멈출 곳이 없다
                self._fail(f'{type(error).__name__}: {error}')
        if time.monotonic() - self.published_sec >= PUBLISH_PERIOD_SEC:
            self._publish()

    def _resume(self) -> None:
        """도구를 붙이려고 멈춘 시뮬레이션을 다시 돌린다."""
        from isaac_common import sim_loop
        if self.paused_sec:
            self.paused_sec = 0.0
            sim_loop.ensure_playing()

    def _step(self) -> None:
        if self.stage_name == CLEANING:
            self._watch()
            return
        import omni.timeline
        timeline = omni.timeline.get_timeline_interface()
        if self.stage_name == PLANNING:
            if not self.future.done():
                return
            self.ready, self.future = self.future.result(), None
            print(f'[청소 연결][{self.job_id}][IK_CLEARANCE] SUCCESS')
            self.paused_sec = time.monotonic()
            timeline.pause()
            self._go(PREPARING)
        else:
            if timeline.is_playing():
                if time.monotonic() - self.paused_sec > PAUSE_TIMEOUT_SEC:
                    raise RuntimeError('도구를 붙이려고 시뮬레이션을 멈추지 못했습니다')
                return
            self._mount_and_start()

    def _mount_and_start(self) -> None:
        box = SimpleNamespace(x_min_m=self.area[0], y_min_m=self.area[1],
                              x_max_m=self.area[2], y_max_m=self.area[3])
        # area 가 이미 base_link 기준이라 로봇 위치는 원점으로 넘긴다
        self._hide_preview()
        with use_ready_plan(self.demo.plan_lib, *self.ready):
            self.cleaner = self.response.make_cleaner(
                self.scenario.spill_for_cleaner(), [box], (0.0, 0.0, 0.0),
                np.asarray(self.start_q, float))
        original_fail = self.cleaner._fail

        def remember(reason: str) -> None:
            self.fail_reason = self.fail_reason or reason      # 처음 이유가 원인이다
            original_fail(reason)

        self.cleaner._fail = remember
        slow_hose(self.cleaner)
        guard_tool(self.cleaner, self.response)
        self._go(CLEANING)          # start() 부터는 동작 중으로 본다 (여기서 실패하면 차체를 안 푼다)
        self.cleaner.start()
        self.paused_sec = 0.0
        self.heard_sec = time.monotonic()        # 붙이는 동안 화면이 멈춘 시간은 끊김으로 보지 않는다

    def _watch(self) -> None:
        cleaner = self.cleaner
        self.progress = min(1.0, cleaner.t / cleaner.plan.duration_sec)
        if cleaner.failed:
            self._fail(self.fail_reason or '청소 동작 실패')
        elif not cleaner.loop.running:
            if cleaner.t < cleaner.plan.duration_sec:
                self._fail('청소 동작이 끝나기 전에 멈춤 (Isaac 콘솔 확인)')
            elif not cleaner.dock_confirmed():
                self._fail('도구가 거치대에 잠긴 것을 확인하지 못함')
            elif self._reconnected():
                self._unlock_base()
                self.progress, self.cleaned = 1.0, True
                self._go(DONE, f'집기·닦기·반납 완료 ({cleaner.plan.duration_sec:.0f}초 경로)')


    def _reconnected(self) -> bool:
        """로봇 연결을 되살리고 확인되면 True. 안 되면 RuntimeError (차체 고정을 유지한 채 실패로 끝난다)."""
        if self.robot is None:
            import builtins
            self.robot = renew_robot_handles(builtins._leak_valve_sim)
            self.renewed_sec = time.monotonic()
            print('[청소 연결] 팔·차체 ROS 연결을 새로 만듦')
            return False
        if time.monotonic() - self.renewed_sec < RECONNECT_WAIT_SEC:
            return False
        error = joint_error_rad(self.robot, self.cleaner.plan.segments[-1].q[-1])
        if error > RECONNECT_TOL_RAD:
            raise RuntimeError(f'청소 뒤 로봇 연결을 되살리지 못함 (관절 차이 {error:.2f} rad)')
        print(f'[청소 연결] 로봇 연결 확인 (관절 차이 {error:.3f} rad)')
        return True


def start() -> CleanBridge:
    """이전 실행을 끄고 새로 시작한다. leak_scenario 가 먼저 켜져 있어야 한다."""
    import builtins
    from isaac_common import usd_utils
    previous = getattr(builtins, '_leak_clean_bridge', None)
    if previous is not None:
        previous.stop()
        builtins._leak_clean_bridge = None
    scenario = getattr(builtins, '_leak_scenario', None)
    if scenario is None:
        raise RuntimeError('leak_scenario.py 를 먼저 실행하세요')
    builtins._leak_clean_bridge = CleanBridge(usd_utils.get_stage(), scenario)
    return builtins._leak_clean_bridge


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, Isaac 안이면 바로 실행한다
if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    start()
