"""
arm_control 의 청소 요청을 받아 실제로 도구를 집어 닦고 거치대에 돌려놓는다 (Isaac Sim 5.x).

집기·닦기·반납 동작은 two_tool_clean.RequestedClean 이 한다: 오른쪽 습식 청소기로 빨아들이고 왼쪽 대걸레로 마무리한다.
이동·손목 확인은 leak_response 쪽이 하므로 spill_response.start() 는 같이 실행하지 않는다 (같은 로봇에 명령이 겹친다).

실행 (leak_scenario.py 를 먼저 실행한 상태에서)
    Window → Script Editor → 이 파일 열기 → Run

토픽 (std_msgs/String JSON. Isaac 의 Python 은 solvent_interfaces 를 못 읽는다)
    구독 /sim/clean_command {id, action: start | cancel, area, start_q, waypoints}   ← arm_control_node
         area: 헤드 가운데가 지나갈 범위 [x_min, y_min, x_max, y_max] (base_link, m), start_q: 지금 팔 관절 6개 (rad)
         waypoints: 카메라 격자로 만든 줄 (없으면 null). 두 도구는 여기서 젖은 범위를 되살려 자기 줄을 다시 만든다
         작업 중에는 같은 id 의 start 를 계속 보내야 한다 (끊기면 멈춘다)
    발행 /sim/clean_state   {id, stage, progress, message, safe_to_move}

도구는 재생 전에 two_tool_clean.prepare() 로 로봇에 달아 둔다 (2_run_remotely.py 가 한다). 안 돼 있으면 여기서
시뮬레이션을 멈추고 단다. 재생 중에 도구가 로봇에서 떨어져 있으면 관절이 로봇을 끌어당겨 시작 자리를 벗어난다.
순서: 차체 고정 → 경로 계산(별도 스레드) → 동작 → 반납 확인 → 차체 풀기

안전
  - 동작 중에는 차체를 월드에 고정한다. 도구가 거치대에 잠긴 것을 확인해야 푼다
  - 명령이 COMMAND_TIMEOUT_SEC 동안 끊기거나 취소되면 그 자세에서 멈춘다
  - 동작 도중 멈추면 도구를 들고 있을 수 있어 safe_to_move=false 로 남는다 → 차체는 고정된 채, 팔도 새 일을 받지 않는다.
    씬을 새로 열어야 풀린다

씬 파일에 저장(Ctrl+S)하지 않는다.
"""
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
MAX_MESSAGES_PER_FRAME = 10
HOME_Q = (0.0, -1.571, 2.007, 0.0, 1.309, 0.0)   # amr_control.yaml home_joints_rad. leak_clean_headless.py 가 쓴다
DRIVE_CONTROLLER_PATH = '/ROS2/ridgeback_drive/ArticulationController'    # 차체를 움직이는 노드 (로봇 에셋)
RECONNECT_WAIT_SEC = 2.0                      # 실제 시간. 새 ROS 노드가 노트북과 연결될 시간
RECONNECT_TOL_RAD = 0.10                      # 되살린 관절 값이 경로 끝과 이 안이어야 한다 (팔 처짐 포함)

IDLE, PLANNING, CLEANING = 'IDLE', 'PLANNING', 'CLEANING'
DONE, FAILED = 'DONE', 'FAILED'
BUSY = (PLANNING, CLEANING)


def parse_start(data: dict) -> tuple:
    """Start 명령 → (area 4개, start_q 6개). 잘못되면 ValueError."""
    area = [float(v) for v in data['area']]
    start_q = [float(v) for v in data['start_q']]
    if len(area) != 4 or len(start_q) != 6 or not all(map(math.isfinite, area + start_q)):
        raise ValueError(f'area 4개, start_q 6개의 숫자가 필요합니다: {data}')
    if area[0] >= area[2] or area[1] >= area[3]:
        raise ValueError(f'area 는 최소값이 최대값보다 작아야 합니다: {area}')
    return area, start_q


def renew_robot_handles(arm_sim):
    """
    ROS 와 로봇 사이 연결을 새로 만들고, 관절을 읽을 수 있는 손잡이(SingleArticulation)를 돌려준다.

    청소하면서 물리 물체나 관절이 바뀌면 Isaac 의 simulation view 가 무효가 된다. 그러면 팔·차체 명령이 먹지 않고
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
        self.stage, self.scenario = stage, scenario
        self.demo = spill_physical_clean
        self.job_id, self.stage_name, self.message = None, IDLE, ''
        self.progress = 0.0
        self.area, self.start_q = [], []
        self.cleaned = False                  # 이 씬에서 청소를 한 번이라도 끝냈는지
        self.robot, self.renewed_sec = None, 0.0      # 청소 뒤 되살린 로봇 손잡이
        self.heard_sec = self.published_sec = 0.0
        # 잠금이 남아 있으면 지난 작업이 도중에 멈춘 씬이다
        self.safe_to_move = not stage.GetPrimAtPath(BASE_LOCK_PATH).IsValid()
        if not self.safe_to_move:
            print('[청소 연결] ⚠ 지난 청소가 도중에 멈춘 씬입니다. 씬을 새로 여세요')
        self.cleaner = self._ready_cleaner()
        self.base_path = self.cleaner.base_path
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
        self.node.destroy_node()

    # ── 로봇 ─────────────────────────────────────────────
    def _ready_cleaner(self):
        """재생 전에 달아 둔 두 도구. 없으면 시뮬레이션을 멈추고 단 뒤 다시 재생한다 (로봇이 처음 자리로 간다)."""
        import builtins
        from isaac_common import sim_loop
        import omni.timeline
        import two_tool_clean
        cleaner = getattr(builtins, '_leak_cleaner', None)
        if cleaner is not None and cleaner.stage == self.stage:
            return cleaner
        playing = omni.timeline.get_timeline_interface().is_playing()
        if playing:
            print('[청소 연결] ⚠ 도구가 달려 있지 않아 시뮬레이션을 멈추고 답니다')
        cleaner = two_tool_clean.prepare()
        if playing:
            sim_loop.ensure_playing()
        return cleaner

    def _base_world(self) -> np.ndarray:
        return self.demo.CleanFloorDemo._body_world(SimpleNamespace(stage=self.stage),
                                                    self.base_path)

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
        self.job_id, self.progress = job_id, 0.0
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
        import two_tool_clean_plan as plan_lib
        self.cleaner.t = 0.0                  # 지난 청소의 시간이 남아 있으면 '동작 중'으로 잘못 본다
        self._lock_base()
        try:
            # 한 번에 흡입기(가운데 약 10% 남김) → 밀대(마무리). 사이에 카메라 재확인 없음 (사용자 결정 2026-12-18)
            self.cleaner.begin(plan_lib.wet_grid(area, points), start_q, self.scenario.spill_for_cleaner())
        except (RuntimeError, ValueError) as error:
            self._fail(f'청소를 시작하지 못함: {error}')
            return
        self._go(PLANNING)

    def _fail(self, reason: str) -> None:
        """멈추고 실패로 끝낸다. 동작을 시작한 뒤면 도구 상태를 믿을 수 없어 차체를 풀지 않는다."""
        # 청소기가 먼저 움직이기 시작하고 다음 프레임에 이쪽 단계가 바뀐다
        moving = self.stage_name == CLEANING or (self.cleaner is not None and self.cleaner.t > 0.0)
        if self.cleaner is not None:
            self.cleaner.stop()
        if moving:
            self.safe_to_move = False
            reason += ' (차체 고정을 유지합니다. 씬을 새로 여세요)'
        elif self.safe_to_move:
            self._unlock_base()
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

    def _step(self) -> None:
        if self.stage_name == PLANNING:
            if self.cleaner.failed:
                self._fail(self.cleaner.fail_reason or '경로 계산 실패')
                return
            if self.cleaner.plan is None:
                return
            print(f'[청소 연결][{self.job_id}][IK_CLEARANCE] SUCCESS')
            kept = self.cleaner.kept
            self._go(CLEANING, '' if kept >= 1.0 else f'손이 안 닿아 가운데 {kept * 100:.0f}% 만 닦음')
        self._watch()

    def _watch(self) -> None:
        cleaner = self.cleaner
        self.progress = min(1.0, cleaner.t / cleaner.plan.duration_sec)
        if cleaner.failed:
            self._fail(cleaner.fail_reason or '청소 동작 실패')
        elif not cleaner.loop.running:
            if cleaner.t < cleaner.plan.duration_sec:
                self._fail('청소 동작이 끝나기 전에 멈춤 (Isaac 콘솔 확인)')
            elif not cleaner.dock_confirmed():
                self._fail('도구가 거치대에 잠긴 것을 확인하지 못함')
            elif self._reconnected():
                self._unlock_base()
                self.progress, self.cleaned = 1.0, True
                self.scenario.finish_by_mop()      # 밀대까지 끝났다: 남은 칸 수를 알린다 (지우기는 설정)
                self._go(DONE, f'두 도구 청소·반납 완료 ({cleaner.plan.duration_sec:.0f}초 경로)')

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
