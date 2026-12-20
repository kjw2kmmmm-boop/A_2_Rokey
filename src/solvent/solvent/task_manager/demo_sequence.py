"""
시연 순서 조율 (ROS 비의존 순수 모듈). demo_sequence_node 와 demo_replay 가 쓴다.

기존 Task Manager 의 정상 배정기(normal_controller)와 누출 대응(safety_supervisor)은 바꾸지 않는다.
이 모듈은 시연 한 판의 순서만 정하고, 이미 있는 신호로 명령을 내고 관측으로 다음 단계를 연다.
  명령: /lift/step, /facility/operation_isaac (CONNECT·FILL), /facility/cutoff_supply,
        /amr_control/open_valve·close_valve (마스터 위 밸브), navigate_to_pose (마스터 홈),
        /task_manager/stop
  관측: /facility/station_state, /lift/status·/master/status, /lift/robot_pose,
  /task_manager/safety_status,
        /leak_event

시연 순서 (사용자 결정 2026-12-18)
  1) N_1 → A 하역·포크 인출·이탈 → A 배관 연결. 동시에 지게차는 N_2 로 가서 포크 삽입까지 하고 인양 전에 정지
  2) 지게차 정지가 관측되면 마스터가 A 위 밸브를 열고 홈으로 간다 → A 주입
  3) 마스터 홈 정지가 관측되면 지게차가 N_2 인양 → B 하역·포크 인출·이탈 → 초기 지정 좌표 복귀 (이탈 뒤 B 배관 연결 병행)
  4) 지게차가 초기점에 정지하면 마스터가 B 위 밸브를 연다 → B 주입. B 실제 공급(FLOWING) 관측을 기록
  A 는 목표량 관측 즉시 시설 차단을 요청하고 실제 정지(STOPPED)를 기록한다. 정상이면 A 잠금만 기다린다
  5) A 실제 정지 + B 실제 공급이 둘 다 관측되면 마스터 A 위 밸브 잠금 이동을 한 번만 요청한다
  6) 누출(/leak_event 또는 매니저 LEAK_RESPONSE)이 오면 새 명령을 멈추고, 매니저의 격리(배정 중지, 두 작업장
     공급 정지, 두 로봇 정지)를 관측으로 확인 → 기존 누출 대응(Nav2·손목 CV·청소·재검사) 단계 관측 →
     운영자 복구 승인 관측 → A·B 위 밸브 잠금 → 마스터 홈·지게차 초기점 정지 관측 → 끝
  통로 예약 대신: 마스터가 통로를 움직이는 명령은 지게차 정지(관측)일 때만 내고, 지게차는 마스터 이동이 끝난 뒤 다시 간다.
  Nav2 안전 경로 실패(nav_wait_codes)는 기다렸다가 같은 단계를 다시 보낸다 (횟수 제한, 다 쓰면 HOLD).

HOLD (fail-safe): 명령 실패·시간 초과, 관측 끊김(stale), 정지 미확인, 매니저 HOLD/ESTOP. HOLD 가 되면
  매니저 정지와 두 작업장 공급 차단을 한 번 요청하고 그 뒤 아무 명령도 내지 않는다 (위 밸브는 그대로, 현장 확인).
기록: 모든 기록은 관측에서만 만든다. 명령 응답은 '접수' 로만 적고 물리 성공으로 적지 않는다.
"""
from dataclasses import dataclass, field
from enum import auto, Enum
from math import hypot, isfinite
from typing import Any, Callable, Mapping, Optional

from ..facility.fill_valve_job import top_valve_id


class CmdKind(Enum):
    """조율기가 내는 명령 종류 (기존 인터페이스 하나에 대응)."""

    LIFT_STEP = auto()       # /lift/step (ForkliftStep): args action, target
    FACILITY_OP = auto()
    # /facility/operation_isaac (FacilityOperation): args operation, station_id, tank_id, target_l
    CUTOFF = auto()          # /facility/cutoff_supply (CutoffSupply): args station_id, reason
    OPEN_VALVE = auto()      # /amr_control/open_valve (CloseValve 형식): args valve_id, navigate
    CLOSE_VALVE = auto()     # /amr_control/close_valve (CloseValve): args valve_id, navigate
    MASTER_HOME = auto()     # navigate_to_pose: 마스터 홈 (좌표는 노드 파라미터)
    STOP_MANAGER = auto()    # /task_manager/stop (Trigger)
    RESUME_MANAGER = auto()  # /task_manager/resume (Trigger): 관측 단절 HOLD 자동 재개


class Mode(Enum):
    """조율기 전체 상태."""

    IDLE = auto()
    NORMAL = auto()
    LEAK = auto()
    COMPLETED = auto()
    HOLD = auto()


class StepState(Enum):
    """단계 하나의 상태."""

    PENDING = auto()
    ISSUED = auto()          # 명령 보냄, 결과 대기
    CONFIRMING = auto()      # 결과는 성공, 관측 확인 대기
    NAV_WAIT = auto()        # Nav2 안전 경로 실패, 기다렸다 다시 보냄
    DONE = auto()
    INTERRUPTED = auto()     # 누출로 끊김


@dataclass(frozen=True)
class Command:
    """노드(또는 재생기)가 실행할 명령 하나. command_id 로 결과를 돌려받는다."""

    command_id: str
    step_id: str
    kind: CmdKind
    args: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Step:
    """
    순서 한 칸.

    kind 가 None 이면 명령 없이 confirm 관측만 기다린다.
    after: 끝나야 시작하는 단계들. gate: 명령 직전 조건(관측). confirm: 끝났다고 볼 관측 조건.
    trigger: gate 와 같지만 기다림이 정상인 조건 (예: A 목표량 도달). trigger 기다림은 trigger_timeout_sec 로 끊는다.
    done_on_confirm: 결과(응답)를 기다리지 않고 confirm 만으로 끝낸다 (긴 주입: 공급 시작 관측이면 다음으로).
    nav_retry: Nav2 안전 경로 실패 때 다시 보낼지. max_attempts: 보내는 최대 횟수.
    """

    step_id: str
    actor: str
    kind: Optional[CmdKind] = None
    args: Mapping[str, Any] = field(default_factory=dict)
    after: tuple = ()
    gate: str = ''
    confirm: str = ''
    trigger: str = ''
    done_on_confirm: bool = False
    nav_retry: bool = False
    max_attempts: int = 1
    milestone: str = ''        # 끝났을 때 남길 기록 이름


@dataclass(frozen=True)
class DemoConfig:
    """시연 설정 (config/demo_sequence.yaml). 시간은 시뮬레이션 s, 거리 m, 양 L."""

    run_id: str = 'demo'
    tank_a: str = 'N_1'
    tank_b: str = 'N_2'
    target_fill_l: float = 900.0
    station_xy_m: Mapping[str, tuple] = field(default_factory=lambda: {'A': (10.4, 6.0),
                                                                       'B': (10.4, 1.0)})
    lift_clear_distance_m: float = 3.5
    command_timeout_sec: float = 300.0
    fill_timeout_sec: float = 300.0
    gate_timeout_sec: float = 120.0
    confirm_timeout_sec: float = 30.0
    isolate_timeout_sec: float = 30.0
    leak_response_timeout_sec: float = 1800.0
    approval_timeout_sec: float = 1800.0
    safety_max_age_sec: float = 3.0
    station_max_age_sec: float = 3.0
    robot_max_age_sec: float = 2.0
    nav_retry_wait_sec: float = 10.0
    nav_max_attempts: int = 3
    nav_wait_codes: tuple = ('NAV_PATH_FAILED', 'NAV2_ABORTED', 'NO_SAFE_PATH')
    empty_tank_max_l: float = 1.0       # 시작 때 이보다 적으면 빈 통으로 본다
    inventory_max_age_sec: float = 30.0  # DB 재고 조회 결과 유효 시간
    # B 차단·B 위 밸브 잠금·배관 분리·두 통 제자리 반납·지게차 초기점까지 (False 면 A 잠금·마스터 홈에서 끝)
    finish_cycle: bool = False
    # 위 밸브 열기·잠그기가 손잡이를 덜 돌려 실패([VALVE_FAILED])하면 다시 잡고 돌리는 최대 횟수 (첫 시도 포함)
    valve_max_attempts: int = 1
    # 누출 복구 승인 뒤 A·B 잠그고 끝내지 않고, 끊긴 정상 단계부터 이어서 한다 (덜 찬 주입은 다시 주입)
    resume_after_leak: bool = False
    # 짐 없는 지게차 단계(출발 칸 주행·포크 정렬·삽입, 대기 위치 주행)가 실패하면 다시 보내는 최대 횟수 (첫 시도 포함).
    # 짐을 든 단계(인양·운반·하역 정렬·하역)와 포크 인출은 탱크 상태를 믿을 수 없어 그대로 HOLD 한다.
    lift_max_attempts: int = 1
    # 관측 단절(Isaac 이 잠깐 멈춤)로 걸린 HOLD 를 자동으로 푸는 최대 횟수. 0 이면 끔 (사람이 푼다).
    # 누출 사건이 없고, 정상 단계 중이었고, 관측이 다시 auto_resume_settle_sec 동안 이어질 때만 /task_manager/resume 을 부른다.
    auto_resume_max_attempts: int = 0
    auto_resume_settle_sec: float = 3.0


# 관측 값 (메시지 상수 이름 그대로. 노드가 숫자를 이 문자열로 바꿔 넣는다)
FLOW_STOPPED, FLOW_FLOWING = 'STOPPED', 'FLOWING'
PIPE_CONNECTED = 'CONNECTED'
PIPE_DISCONNECTED = 'DISCONNECTED'
VALVE_RETRY_TAG = '[VALVE_FAILED]'
# task_ros_bridge._stop_lift 결과: 누가 지게차를 세웠다 (재시도하지 않는다)
LIFT_STOP_TAG = '정지 요청'   # amr_control_node._verify 실패 메시지 머리
MOTION_STOPPED = 'STOPPED'
SAFETY_CLEAR, SAFETY_LEAK = 'CLEAR', 'LEAK_RESPONSE'
SAFETY_BLOCKING = ('HOLD', 'ESTOP')
# 이 말이 들어간 HOLD 사유만 자동 재개 대상 (safety_supervisor 의 '관측 단절', 이 조율기의 '관측 끊김')
OBSERVATION_LOSS_TAGS = ('관측 단절', '관측 끊김')
AUTO_RESUME_TAG = 'AUTO_RESUME'
LEAK_OVER_STAGES = ('done', 'failed')
# 이 단계의 /leak_event 는 누출 시작이 아니다 (fill_valve_coordinator 와 같음)


def normal_plan(cfg: DemoConfig) -> list:
    """정상 순서 (누출 전). 단계 이름: L 지게차, F 시설, M 마스터."""
    a, b = cfg.tank_a, cfg.tank_b
    lift = CmdKind.LIFT_STEP
    steps = [
        # 시작 조건: DB(탱크 위치·양)와 현재 시설·로봇·안전 상태가 시연 시작 상태와 맞아야 첫 명령을 낸다
        Step('S00_initial_state', 'observe', confirm='initial_state_ok',
             milestone='initial_state_confirmed'),
        Step('L01_drive_N1', 'lift', lift, {'action': 'drive', 'target': a, 'tank_id': a},
             ('S00_initial_state',)),
        Step('L02_align_pickup_N1', 'lift', lift, {'action': 'align_pickup', 'target': a,
                                                   'tank_id': a}, ('L01_drive_N1',)),
        Step('L03_insert_N1', 'lift', lift, {'action': 'insert_forks', 'target': a, 'tank_id': a},
             ('L02_align_pickup_N1',)),
        Step('L04_lift_N1', 'lift', lift, {'action': 'lift', 'target': a, 'tank_id': a},
             ('L03_insert_N1',)),
        Step('L05_drive_A', 'lift', lift, {'action': 'drive', 'target': 'A', 'tank_id': a},
             ('L04_lift_N1',)),
        Step('L06_align_dropoff_A', 'lift', lift, {'action': 'align_dropoff', 'target': 'A',
                                                   'tank_id': a}, ('L05_drive_A',)),
        Step('L07_lower_A', 'lift', lift, {'action': 'lower', 'target': 'A', 'tank_id': a},
             ('L06_align_dropoff_A',)),
        Step('L08_withdraw_A', 'lift', lift, {'action': 'withdraw_forks', 'target': 'A',
                                              'tank_id': a}, ('L07_lower_A',),
             milestone='A_dropoff_withdrawn'),
        # 이탈: 지게차가 A 에서 lift_clear_distance_m 넘게 떠난 것이 관측되면 배관을 연결한다
        Step('F01_connect_A', 'station_A', CmdKind.FACILITY_OP,
             {'operation': 'CONNECT', 'station_id': 'A', 'tank_id': a}, ('L08_withdraw_A',),
             gate='lift_clear_A', confirm='pipe_A_connected', milestone='A_pipe_connected'),
        Step('L10_drive_N2', 'lift', lift, {'action': 'drive', 'target': b, 'tank_id': b},
             ('L08_withdraw_A',)),
        Step('L11_align_pickup_N2', 'lift', lift, {'action': 'align_pickup', 'target': b,
                                                   'tank_id': b}, ('L10_drive_N2',)),
        Step('L12_insert_N2', 'lift', lift, {'action': 'insert_forks', 'target': b, 'tank_id': b},
             ('L11_align_pickup_N2',)),
        Step('L13_hold_before_lift_N2', 'lift', None, {}, ('L12_insert_N2',),
             confirm='lift_stopped',
             milestone='lift_stopped_before_lift_N2'),
        # 마스터 통로 이동: 지게차 정지 관측일 때만
        Step('M01_open_A', 'master', CmdKind.OPEN_VALVE, {'valve_id': top_valve_id(a),
                                                          'navigate': True},
             ('F01_connect_A', 'L13_hold_before_lift_N2'), gate='lift_stopped', nav_retry=True,
             max_attempts=cfg.nav_max_attempts, milestone='A_top_valve_open_reported'),
        Step('M02_home_after_A', 'master', CmdKind.MASTER_HOME, {}, ('M01_open_A',),
             gate='lift_stopped',
             confirm='master_stopped', nav_retry=True, max_attempts=cfg.nav_max_attempts,
             milestone='master_home_stopped'),
        Step('F02_fill_A', 'station_A', CmdKind.FACILITY_OP,
             {'operation': 'FILL', 'station_id': 'A', 'tank_id': a, 'target_l': cfg.target_fill_l},
             ('M01_open_A',
              ), confirm='A_flowing', done_on_confirm=True, milestone='A_supply_started'),
        Step('F03_cutoff_A', 'supply_A', CmdKind.CUTOFF, {'station_id': 'A', 'reason': 'A 목표량 도달'},
             ('F02_fill_A',
              ), trigger='A_target_reached', confirm='A_stopped', done_on_confirm=True,
             milestone='A_actual_stop'),   # 차단 응답은 접수일 뿐이라 실제 정지 관측으로 끝낸다
        # 마스터 홈 정지 뒤에 지게차 재개
        Step('L14_lift_N2', 'lift', lift, {'action': 'lift', 'target': b, 'tank_id': b},
             ('M02_home_after_A',),
             gate='master_stopped'),
        Step('L15_drive_B', 'lift', lift, {'action': 'drive', 'target': 'B', 'tank_id': b},
             ('L14_lift_N2',)),
        Step('L16_align_dropoff_B', 'lift', lift, {'action': 'align_dropoff', 'target': 'B',
                                                   'tank_id': b}, ('L15_drive_B',)),
        Step('L17_lower_B', 'lift', lift, {'action': 'lower', 'target': 'B', 'tank_id': b},
             ('L16_align_dropoff_B',)),
        Step('L18_withdraw_B', 'lift', lift, {'action': 'withdraw_forks', 'target': 'B',
                                              'tank_id': b}, ('L17_lower_B',),
             milestone='B_dropoff_withdrawn'),
        Step('L19_drive_initial', 'lift', lift, {'action': 'drive', 'target': 'lift_initial'},
             ('L18_withdraw_B',)),
        Step('L20_stopped_initial', 'lift', None, {}, ('L19_drive_initial',),
             confirm='lift_stopped',
             milestone='lift_stopped_at_initial'),
        Step('F04_connect_B', 'station_B', CmdKind.FACILITY_OP,
             {'operation': 'CONNECT', 'station_id': 'B', 'tank_id': b}, ('L18_withdraw_B',),
             gate='lift_clear_B', confirm='pipe_B_connected', milestone='B_pipe_connected'),
        Step('M03_open_B', 'master', CmdKind.OPEN_VALVE, {'valve_id': top_valve_id(b),
                                                          'navigate': True},
             ('F04_connect_B', 'L20_stopped_initial'), gate='lift_stopped', nav_retry=True,
             max_attempts=cfg.nav_max_attempts, milestone='B_top_valve_open_reported'),
        Step('F05_fill_B', 'station_B', CmdKind.FACILITY_OP,
             {'operation': 'FILL', 'station_id': 'B', 'tank_id': b, 'target_l': cfg.target_fill_l},
             ('M03_open_B',
              ), confirm='B_flowing', done_on_confirm=True, milestone='B_actual_supply_start'),
        # A 실제 정지 + B 실제 공급이 둘 다 관측된 뒤 한 번만 요청
        Step('M04_close_A', 'master', CmdKind.CLOSE_VALVE, {'valve_id': top_valve_id(a),
                                                            'navigate': True},
             ('F03_cutoff_A', 'F05_fill_B'), gate='lift_stopped', max_attempts=1,
             milestone='A_top_valve_close_reported'),
        Step('M05_home_end', 'master', CmdKind.MASTER_HOME, {}, ('M04_close_A',),
             gate='lift_stopped',
             confirm='master_stopped', nav_retry=True, max_attempts=cfg.nav_max_attempts,
             milestone='master_home_stopped_end'),
    ]
    if cfg.finish_cycle:
        steps += finish_steps(cfg)
    return steps


def _transfer(prefix: str, tank: str, source: str, target: str, after: tuple, gate: str,
              milestone: str) -> list:
    """지게차 한 번 이송 (팀 TransferSequence 순서: 집기 4단계 → 옮기기 4단계)."""
    lift = CmdKind.LIFT_STEP
    actions = [('drive', source), ('align_pickup', source), ('insert_forks', source),
               ('lift', source), ('drive', target), ('align_dropoff', target),
               ('lower', target), ('withdraw_forks', target)]
    steps, previous = [], after
    for index, (action, site) in enumerate(actions):
        step_id = f'{prefix}{index}_{action}_{site}'
        last = index == len(actions) - 1
        steps.append(Step(step_id, 'lift', lift, {'action': action, 'target': site,
                                                  'tank_id': tank}, previous,
                          gate=gate if index == 0 else '', milestone=milestone if last else ''))
        previous = (step_id,)
    return steps


def finish_steps(cfg: DemoConfig) -> list:
    """
    정상 순서 마무리 (finish_cycle). 로봇은 번갈아 움직인다 (사용자 결정 2026-12-18).

    A 잠금·마스터 홈 → A 배관 분리 → 지게차가 A 의 통을 제자리로 → 초기점 (B 는 그동안 주입)
    → B 목표량·차단 → 마스터 B 위 밸브 잠금 → 홈 → B 배관 분리 → 지게차가 B 의 통을 제자리로 → 초기점.
    """
    a, b = cfg.tank_a, cfg.tank_b
    lift = CmdKind.LIFT_STEP
    steps = [
        Step('F06_cutoff_B', 'supply_B', CmdKind.CUTOFF, {'station_id': 'B', 'reason': 'B 목표량 도달'},
             ('F05_fill_B',), trigger='B_target_reached', confirm='B_stopped',
             done_on_confirm=True, milestone='B_actual_stop'),
        # 지게차 포크는 배관이 접힌 작업장에만 들어간다 (Isaac _guarded_stations)
        Step('F07_disconnect_A', 'station_A', CmdKind.FACILITY_OP,
             {'operation': 'DISCONNECT', 'station_id': 'A', 'tank_id': a}, ('M04_close_A',),
             confirm='pipe_A_disconnected', milestone='A_pipe_disconnected'),
    ]
    back_a = _transfer('L3', a, 'A', a, ('M05_home_end', 'F07_disconnect_A',
                                         'L20_stopped_initial'), 'master_stopped',
                       'A_tank_returned')
    steps += back_a + [
        Step('L38_drive_initial', 'lift', lift, {'action': 'drive', 'target': 'lift_initial'},
             (back_a[-1].step_id,), gate='master_stopped'),
        Step('L39_stopped_initial', 'lift', None, {}, ('L38_drive_initial',),
             confirm='lift_stopped_at_initial', milestone='lift_stopped_after_A_return'),
        Step('M06_close_B', 'master', CmdKind.CLOSE_VALVE, {'valve_id': top_valve_id(b),
                                                            'navigate': True},
             ('F06_cutoff_B', 'L39_stopped_initial'), gate='lift_stopped', nav_retry=True,
             max_attempts=cfg.nav_max_attempts, milestone='B_top_valve_close_reported'),
        Step('M07_home_final', 'master', CmdKind.MASTER_HOME, {}, ('M06_close_B',),
             gate='lift_stopped', confirm='master_stopped', nav_retry=True,
             max_attempts=cfg.nav_max_attempts, milestone='master_home_stopped_final'),
        Step('F08_disconnect_B', 'station_B', CmdKind.FACILITY_OP,
             {'operation': 'DISCONNECT', 'station_id': 'B', 'tank_id': b}, ('M06_close_B',),
             confirm='pipe_B_disconnected', milestone='B_pipe_disconnected'),
    ]
    back_b = _transfer('L4', b, 'B', b, ('M07_home_final', 'F08_disconnect_B'),
                       'master_stopped', 'B_tank_returned')
    steps += back_b + [
        Step('L50_drive_initial', 'lift', lift,
             {'action': 'drive', 'target': 'lift_initial'}, (back_b[-1].step_id,),
             gate='master_stopped'),
        Step('L51_stopped_initial', 'lift', None, {}, ('L50_drive_initial',),
             confirm='lift_stopped_at_initial', milestone='lift_stopped_at_initial_end'),
    ]
    return steps


def unloaded_lift_steps(steps: list) -> frozenset:
    """
    다시 보내도 되는 짐 없는 지게차 단계 id. steps 는 계획 순서 그대로여야 한다.

    인양(lift) 뒤 하역(lower) 전까지는 짐을 든 것으로 본다. 포크 인출은 '탱크가 움직였다' 실패가 있어 뺀다.
    """
    carrying, unloaded = False, set()
    for step in steps:
        if step.kind != CmdKind.LIFT_STEP:
            continue
        action = step.args.get('action')
        if action == 'lift':
            carrying = True
        elif action == 'lower':
            carrying = False
        elif action in ('align_pickup', 'insert_forks') or (action == 'drive' and not carrying):
            unloaded.add(step.step_id)
    return frozenset(unloaded)


def leak_plan(cfg: DemoConfig) -> list:
    """누출 뒤 순서. X 는 기존 누출 대응을 관측만 하는 단계, R 은 복구 뒤 마무리."""
    a, b = cfg.tank_a, cfg.tank_b
    observe = [
        Step('X01_isolation_observed', 'observe', confirm='isolated',
             milestone='isolation_observed'),
        Step('X02_leak_response_done', 'observe', after=('X01_isolation_observed',),
             confirm='leak_cleaned',
             milestone='leak_response_done'),
        Step('X03_recovery_approved', 'observe', after=('X02_leak_response_done',),
             confirm='recovered',
             milestone='recovery_approved'),
    ]
    if cfg.resume_after_leak:
        # 위 밸브는 그대로 두고 마스터만 홈에 세운 뒤, 끊긴 정상 단계부터 다시 한다 (_resume)
        return observe + [
            Step('R10_master_home', 'master', CmdKind.MASTER_HOME, {}, ('X03_recovery_approved',),
                 gate='lift_stopped', confirm='master_stopped', nav_retry=True,
                 max_attempts=cfg.nav_max_attempts, milestone='master_home_before_resume'),
        ]
    return observe + [
        Step('R01_close_A', 'master', CmdKind.CLOSE_VALVE, {'valve_id': top_valve_id(a),
                                                            'navigate': True},
             # 스토리: 공급 정지가 확인된 상태에서 잠근다
             ('X03_recovery_approved',
              ), gate='lift_stopped_A_stopped', nav_retry=True, max_attempts=cfg.nav_max_attempts,
             milestone='A_top_valve_close_reported'),
        Step('R02_close_B', 'master', CmdKind.CLOSE_VALVE, {'valve_id': top_valve_id(b),
                                                            'navigate': True},
             ('R01_close_A',
              ), gate='lift_stopped_B_stopped', nav_retry=True, max_attempts=cfg.nav_max_attempts,
             milestone='B_top_valve_close_reported'),
        Step('R03_master_home', 'master', CmdKind.MASTER_HOME, {}, ('R02_close_B',),
             gate='lift_stopped',
             confirm='master_stopped', nav_retry=True, max_attempts=cfg.nav_max_attempts,
             milestone='master_home_stopped_end'),
        Step('R04_lift_initial', 'lift', None, {}, ('R03_master_home',),
             confirm='lift_stopped_at_initial',
             milestone='lift_waiting_at_initial'),
    ]


@dataclass
class _Track:
    step: Step
    state: StepState = StepState.PENDING
    attempts: int = 0
    since_sec: float = 0.0      # 지금 상태에 들어온 시각 (gate·confirm·결과 기한)
    command_id: str = ''


@dataclass
class _Seen:
    value: Mapping[str, Any]
    t_sec: float
    source: str


class DemoSequence:
    """
    시연 한 판. start() → (on_* 관측·결과 입력, tick(now)) 반복. 각 호출은 실행할 Command 목록을 돌려준다.

    now_sec 는 관측과 같은 시계(시뮬레이션 시간)여야 한다. records 에 관측 기반 기록이 쌓인다.
    """

    def __init__(self, cfg: DemoConfig, lift_initial_xy_m: Optional[tuple] = None,
                 initial_tolerance_m: float = 0.5) -> None:
        self.cfg = cfg
        self.mode = Mode.IDLE
        self.hold_reason = ''
        self.records: list = []
        self.lift_initial_xy_m = lift_initial_xy_m
        self.initial_tolerance_m = initial_tolerance_m
        self._tracks: dict = {}
        self._lift_retryable: frozenset = frozenset()
        self._by_command: dict = {}
        self._background: dict = {}           # 끝난 단계지만 결과가 아직 올 명령 (긴 FILL)
        self._seen: dict = {}                 # 관측 이름 → _Seen
        self._leak_phases_seen: list = []
        self._milestones: set = set()
        self._initial_fail = ''
        self._now = 0.0
        self._seq = 0
        self._hold_from = Mode.IDLE           # HOLD 직전 상태 (자동 재개는 NORMAL 에서 걸린 HOLD 만)
        self._auto_resumes = 0
        self._settle_since = -1.0             # 관측이 다시 이어지기 시작한 시각 (-1: 아직)
        self._resume_command = ''             # 결과를 기다리는 자동 재개 명령 id

    # ---- 입력 -------------------------------------------------------------------------------

    def start(self, now_sec: float, preset_done: tuple = (), start_condition: str = '') -> list:
        """
        정상 순서를 시작한다.

        preset_done: 중간 단계부터 시작하는 별도 회차에서 이미 끝난 것으로 둘 단계들 (시작 조건).
        이때 start_condition 에 그 회차의 시작 상태를 사람이 읽을 수 있게 적는다 (기록에 남는다).
        """
        self._now = now_sec
        self.mode = Mode.NORMAL
        self._load(normal_plan(self.cfg), now_sec)
        unknown = [s for s in preset_done if s not in self._tracks]
        if unknown:
            raise ValueError(f'없는 단계: {unknown}')
        if preset_done and not start_condition:
            raise ValueError('preset_done 에는 start_condition 이 필요하다')
        self._record('run_started', {'run_id': self.cfg.run_id, 'preset_done': list(preset_done),
                                     'start_condition': start_condition}, 'coordinator')
        for step_id in preset_done:
            self._done(self._tracks[step_id], 'preset')
        return self.tick(now_sec)

    def on_station(self, now_sec: float, station_id: str, flow: str, pipe: str, volume_l: float,
                   tank_id: str = '', source: str = 'ros') -> list:
        """/facility/station_state 하나."""
        self._observe(f'station_{station_id}', {'flow': flow, 'pipe': pipe, 'volume_l': volume_l,
                                                'tank_id': tank_id}, now_sec, source)
        return self.tick(now_sec)

    def on_inventory(self, now_sec: float, tanks: Mapping[str, Mapping[str, Any]],
                     source: str = 'db') -> list:
        """DB 재고 조회 결과. tanks: tank_id → {'slot': 마지막 위치 칸, 'volume_l': 양 L}."""
        self._observe('inventory', {'tanks': {k: dict(v) for k, v in tanks.items()}}, now_sec,
                      source)
        return self.tick(now_sec)

    def on_robot(self, now_sec: float, robot_id: str, motion: str, xy_m: Optional[tuple] = None,
                 source: str = 'ros') -> list:
        """/<robot>/status 또는 /<robot>/robot_pose. xy_m 이 없으면 이전 위치를 유지한다."""
        old = self._seen.get(f'robot_{robot_id}')
        if xy_m is None and old is not None:
            xy_m = old.value.get('xy_m')
        self._observe(f'robot_{robot_id}', {'motion': motion, 'xy_m': xy_m}, now_sec, source)
        return self.tick(now_sec)

    def on_safety(self, now_sec: float, mode: str, leak_phase: str, dispatch_allowed: bool,
                  safety_confirmed: bool, source: str = 'ros', incident_id: str = '',
                  reason: str = '') -> list:
        """
        /task_manager/safety_status 하나.

        mode 는 CLEAR, LEAK_RESPONSE, RECOVERING, HOLD, ESTOP. incident_id·reason 은 자동 재개 판단용.
        """
        old = self._seen.get('safety')
        self._observe('safety', {'mode': mode, 'leak_phase': leak_phase,
                                 'dispatch_allowed': dispatch_allowed,
                                 'safety_confirmed': safety_confirmed,
                                 'incident_id': incident_id, 'reason': reason}, now_sec, source)
        if leak_phase and (not self._leak_phases_seen or self._leak_phases_seen[-1] != leak_phase):
            self._leak_phases_seen.append(leak_phase)
            self._record('leak_phase_observed', {'leak_phase': leak_phase}, source)
        if old is None or old.value['mode'] != mode:
            self._record('safety_mode_observed', {'mode': mode,
                                                  'dispatch_allowed': dispatch_allowed}, source)
        if mode == SAFETY_LEAK and self.mode == Mode.NORMAL:
            return self._enter_leak(now_sec, f'매니저 {mode}', source)
        return self.tick(now_sec)

    def on_leak_event(self, now_sec: float, stage: str, detail: Mapping[str, Any],
                      source: str = 'ros') -> list:
        """/leak_event (JSON). 끝 단계(done·failed)는 누출 시작으로 보지 않는다."""
        if stage in LEAK_OVER_STAGES:
            self._record('leak_event_closed', {'stage': stage}, source)
            return self.tick(now_sec)
        self._record('leak_detected', {'stage': stage, **dict(detail)}, source)
        if self.mode == Mode.NORMAL:
            return self._enter_leak(now_sec, 'CCTV 누출 감지', source)
        return self.tick(now_sec)

    def on_result(self, now_sec: float, command_id: str, success: bool, code: str = '',
                  message: str = '', source: str = 'ros') -> list:
        """명령 결과. 모르는(늦은·이전 시도) command_id 는 기록만 하고 무시한다."""
        self._now = now_sec
        if command_id and command_id == self._resume_command:
            return self._on_resume_result(now_sec, success, message, source)
        track = self._by_command.pop(command_id, None)
        if track is None:
            bg = self._background.pop(command_id, None)
            if bg is not None:
                self._record('late_result', {'step': bg, 'success': success, 'code': code}, source)
                # 주입이 차단 전에 실패로 끝나면 공급 상태를 믿을 수 없다
                if (not success and self.mode == Mode.NORMAL and bg == 'F02_fill_A'
                        and 'A_actual_stop' not in self._milestones):
                    return self._hold(f'{bg} 실패 {code}: {message}')
            else:
                self._record('ignored_result', {'command_id': command_id, 'success': success},
                             source)
            return self.tick(now_sec)
        step = track.step
        self._record('result_received', {'step': step.step_id, 'success': success, 'code': code,
                                         'message': message}, source)
        if track.state not in (StepState.ISSUED, StepState.CONFIRMING):
            return self.tick(now_sec)
        if success:
            if step.confirm:
                track.state, track.since_sec = StepState.CONFIRMING, now_sec
            else:
                self._done(track, source)
            return self.tick(now_sec)
        if (step.kind in (CmdKind.OPEN_VALVE, CmdKind.CLOSE_VALVE) and VALVE_RETRY_TAG in message
                and track.attempts < self.cfg.valve_max_attempts):
            # 손잡이가 덜 돌았다 (2026-12-18 Isaac: 34°/90°). 기다렸다 같은 명령을 다시 보낸다 (gate 다시 확인)
            track.state, track.since_sec = StepState.NAV_WAIT, now_sec
            self._record('valve_retry', {'step': step.step_id, 'message': message,
                                         'attempt': track.attempts}, source)
            return self.tick(now_sec)
        if (step.kind == CmdKind.LIFT_STEP and step.step_id in self._lift_retryable
                and LIFT_STOP_TAG not in message and track.attempts < self.cfg.lift_max_attempts):
            # Isaac 쪽 단계 재시도까지 실패했다 (2026-12-18: 회전 밀림·통로 회전 중단). 기다렸다 다시 보낸다
            track.state, track.since_sec = StepState.NAV_WAIT, now_sec
            self._record('lift_retry', {'step': step.step_id, 'code': code, 'message': message,
                                        'attempt': track.attempts}, source)
            return self.tick(now_sec)
        if (
                step.nav_retry and code in self.cfg.nav_wait_codes and track.attempts <
                step.max_attempts):
            track.state, track.since_sec = StepState.NAV_WAIT, now_sec
            self._record('nav_wait', {'step': step.step_id, 'code': code,
                                      'attempt': track.attempts}, source)
            return self.tick(now_sec)
        return self._hold(f'{step.step_id} 실패 {code}: {message}')

    # ---- 진행 -------------------------------------------------------------------------------

    def tick(self, now_sec: float) -> list:
        """기한·관측 끊김 확인과 다음 명령 계산."""
        self._now = now_sec
        if self.mode == Mode.HOLD:
            return self._auto_resume(now_sec)
        if self.mode not in (Mode.NORMAL, Mode.LEAK):
            return []
        stale = self._stale_reason(now_sec)
        if stale:
            return self._hold(stale)
        safety = self._fresh('safety', self.cfg.safety_max_age_sec)
        if safety is not None and safety['mode'] in SAFETY_BLOCKING:
            return self._hold(f'매니저 {safety["mode"]}')
        commands: list = []
        for track in self._tracks.values():
            result = self._advance(track, now_sec, commands)
            if result is not None:
                return result
        if all(t.state == StepState.DONE for t in self._tracks.values()):
            if self.mode == Mode.LEAK and getattr(self, '_normal_saved', None) is not None:
                return commands + self._resume(now_sec)
            self.mode = Mode.COMPLETED
            self._record('demo_completed', {'note': '관측 기준 논리 완료 (물리 성공 판정 아님)'}, 'coordinator')
        return commands

    def _advance(self, track: _Track, now_sec: float, commands: list) -> Optional[list]:
        """단계 하나를 진행한다. HOLD 가 되면 HOLD 명령 목록을 돌려준다."""
        step, cfg = track.step, self.cfg
        if track.state == StepState.PENDING:
            if not all(
                       self._tracks[d].state == StepState.DONE
                       for d in step.after if d in self._tracks):
                return None
            if track.since_sec < 0:          # 선행이 끝난 시각부터 gate 기한을 잰다
                track.since_sec = now_sec
            for cond, limit, label in ((step.trigger, cfg.fill_timeout_sec, '조건'),
                                       (step.gate, cfg.gate_timeout_sec, '선행 관측')):
                if cond and not self._check(cond):
                    if now_sec - track.since_sec > limit:
                        return self._hold(f'{step.step_id} {label} 미확인: {cond}')
                    return None
            if step.actor != 'observe' and any(t.state in (StepState.ISSUED, StepState.NAV_WAIT)
                                               and t.step.actor == step.actor and t is not track
                                               for t in self._tracks.values()):
                return None                  # 같은 로봇·작업장에 명령은 하나씩
            if step.kind is None:
                track.state, track.since_sec = StepState.CONFIRMING, now_sec
            else:
                self._issue(track, now_sec, commands)
            return None
        if track.state == StepState.NAV_WAIT:
            if now_sec - track.since_sec >= cfg.nav_retry_wait_sec:
                if step.gate and not self._check(step.gate):
                    return None
                self._issue(track, now_sec, commands)
            return None
        if track.state in (StepState.ISSUED,
                           StepState.CONFIRMING) and step.confirm and self._check(step.confirm):
            if track.state == StepState.CONFIRMING or step.done_on_confirm:
                if track.state == StepState.ISSUED:
                    self._by_command.pop(track.command_id, None)
                    self._background[track.command_id] = step.step_id
                self._done(track, 'observation')
            return None
        limit = (
            self._confirm_limit(step) if track.state == StepState.CONFIRMING else
            self._result_limit(step))
        if track.state in (StepState.ISSUED,
                           StepState.CONFIRMING) and now_sec - track.since_sec > limit:
            what = '관측 확인' if track.state == StepState.CONFIRMING else '결과'
            why = (
                f' — {self._initial_fail}' if step.confirm == 'initial_state_ok' and
                self._initial_fail else '')
            return self._hold(f'{step.step_id} {what} 기한 초과 ({limit:.0f} s){why}')
        return None

    def _confirm_limit(self, step: Step) -> float:
        cfg = self.cfg
        return {'isolated': cfg.isolate_timeout_sec, 'leak_cleaned': cfg.leak_response_timeout_sec,
                'recovered': cfg.approval_timeout_sec}.get(step.confirm, cfg.confirm_timeout_sec)

    def _result_limit(self, step: Step) -> float:
        return (
            self.cfg.fill_timeout_sec if step.kind == CmdKind.FACILITY_OP else
            self.cfg.command_timeout_sec)

    def _issue(self, track: _Track, now_sec: float, commands: list) -> None:
        self._seq += 1
        track.attempts += 1
        track.command_id = f'{self.cfg.run_id}/{track.step.step_id}/a{track.attempts}'
        track.state, track.since_sec = StepState.ISSUED, now_sec
        self._by_command[track.command_id] = track
        commands.append(Command(track.command_id, track.step.step_id, track.step.kind,
                                dict(track.step.args)))
        self._record('command_sent', {'step': track.step.step_id, 'command_id': track.command_id,
                                      'kind': track.step.kind.name, 'args': dict(track.step.args)},
                     'coordinator')

    def _done(self, track: _Track, source: str) -> None:
        track.state = StepState.DONE
        self._record('step_done', {'step': track.step.step_id}, source)
        if track.step.milestone:
            self._milestones.add(track.step.milestone)
            self._record(track.step.milestone, {'step': track.step.step_id}, source)

    def _load(self, steps: list, now_sec: float) -> None:
        self._tracks = {s.step_id: _Track(s, since_sec=-1.0) for s in steps}
        self._lift_retryable = unloaded_lift_steps(steps)

    def _enter_leak(self, now_sec: float, why: str, source: str) -> list:
        """새 명령을 멈추고 누출 순서로 바꾼다. 진행 중이던 명령 결과는 늦은 결과로만 남긴다."""
        interrupted = [t.step.step_id for t in self._tracks.values()
                       if t.state in (StepState.ISSUED, StepState.CONFIRMING, StepState.NAV_WAIT)]
        for t in self._tracks.values():
            if t.state in (StepState.ISSUED, StepState.CONFIRMING, StepState.NAV_WAIT):
                t.state = StepState.INTERRUPTED
                if t.command_id in self._by_command:
                    self._background[t.command_id] = (
                        self._by_command.pop(t.command_id).step.step_id)
        # 누출 전에 A 잠금 결과(성공)를 이미 받았으면 복구 뒤 A 를 다시 잠그러 가지 않는다 (마스터 통로 이동 1회 절약)
        normal_a_close = self._tracks.get('M04_close_A')
        a_already_closed = normal_a_close is not None and normal_a_close.state == StepState.DONE
        self.mode = Mode.LEAK
        self._record('leak_mode_entered', {'why': why, 'interrupted': interrupted,
                                           'new_dispatch': 'stopped',
                                           'a_already_closed': a_already_closed}, source)
        self._normal_saved = self._tracks if self.cfg.resume_after_leak else None
        self._load(leak_plan(self.cfg), now_sec)
        if a_already_closed and 'R01_close_A' in self._tracks:
            self._done(self._tracks['R01_close_A'], 'skipped: M04_close_A 결과 성공을 누출 전에 받음')
        return self.tick(now_sec)

    # (끊긴 주입 단계, 그 작업장 차단 단계, 작업장)
    _FILL_PAIRS = (('F02_fill_A', 'F03_cutoff_A', 'A'), ('F05_fill_B', 'F06_cutoff_B', 'B'))

    def _resume(self, now_sec: float) -> list:
        """누출 복구 뒤 정상 순서로 돌아간다. 끊긴 단계는 처음부터 다시 보내고, 덜 찬 주입은 다시 주입한다."""
        tracks, self._normal_saved = self._normal_saved, None
        restarted = self._restart_unfinished(tracks)
        self.mode = Mode.NORMAL
        self._record('normal_resumed', {'restarted': restarted}, 'coordinator')
        return self.tick(now_sec)

    def _restart_unfinished(self, tracks: dict) -> list:
        """끝나지 않은 단계를 처음부터 다시 보낼 수 있게 되돌리고 그 단계 id 들을 돌려준다."""
        restarted = []
        for track in tracks.values():
            if track.state != StepState.DONE:
                if track.state != StepState.PENDING:
                    restarted.append(track.step.step_id)
                track.state, track.since_sec, track.attempts = StepState.PENDING, -1.0, 0
                track.command_id = ''
        for fill_id, cutoff_id, sid in self._FILL_PAIRS:
            fill, cutoff = tracks.get(fill_id), tracks.get(cutoff_id)
            # 차단 전에 누출로 공급이 끊겼다: 같은 FILL 을 다시 보내 목표량까지 채운다
            if (fill is not None and fill.state == StepState.DONE
                    and (cutoff is None or cutoff.state != StepState.DONE)
                    and not self._target_reached(sid)):
                fill.state, fill.since_sec, fill.attempts = StepState.PENDING, -1.0, 0
                restarted.append(fill_id)
        # 누출 전에 보낸 명령의 늦은 결과(취소·실패)가 재개한 단계를 HOLD 시키지 않게 버린다
        self._background.clear()
        self._by_command.clear()
        self._tracks = tracks
        self._lift_retryable = unloaded_lift_steps([t.step for t in tracks.values()])
        return restarted

    # ---- 관측 단절 HOLD 자동 재개 -----------------------------------------------------------

    def _auto_resume_allowed(self) -> str:
        """자동 재개를 못 하는 이유. 할 수 있으면 빈 문자열."""
        if self._auto_resumes >= self.cfg.auto_resume_max_attempts:
            return f'자동 재개 {self.cfg.auto_resume_max_attempts}번 다 씀'
        if self._hold_from != Mode.NORMAL:
            return '정상 단계가 아닐 때 걸린 HOLD (누출 대응 중이면 사람이 푼다)'
        safety = self._fresh('safety', self.cfg.safety_max_age_sec)
        if safety is None or safety['mode'] != 'HOLD':
            return '매니저 HOLD 관측 없음'
        if safety.get('incident_id'):
            return '누출 사건이 열려 있음'
        reasons = (self.hold_reason, safety.get('reason', ''))
        if not any(tag in text for text in reasons for tag in OBSERVATION_LOSS_TAGS):
            return f'관측 단절 HOLD 가 아님: {self.hold_reason}'
        if not safety.get('safety_confirmed'):
            return '공급·로봇 정지가 아직 확인되지 않음'
        return ''

    def _auto_resume(self, now_sec: float) -> list:
        """HOLD 중 매 tick: 관측 단절 HOLD 면 관측이 다시 이어진 뒤 매니저 재개를 요청한다."""
        if self._resume_command or self._auto_resume_allowed() or self._stale_reason(now_sec):
            self._settle_since = -1.0
            return []
        if self._settle_since < 0:
            self._settle_since = now_sec
        if now_sec - self._settle_since < self.cfg.auto_resume_settle_sec:
            return []
        self._auto_resumes += 1
        self._seq += 1
        self._resume_command = f'{self.cfg.run_id}/{AUTO_RESUME_TAG}/{self._auto_resumes}'
        self._record('auto_resume_requested', {'hold_reason': self.hold_reason,
                                               'attempt': self._auto_resumes}, 'coordinator')
        return [Command(self._resume_command, AUTO_RESUME_TAG, CmdKind.RESUME_MANAGER, {})]

    def _on_resume_result(self, now_sec: float, success: bool, message: str, source: str) -> list:
        """재개 결과. 성공이면 끊긴 정상 단계부터 다시 하고, 실패면 HOLD 그대로 (사람이 푼다)."""
        self._resume_command, self._settle_since = '', -1.0
        self._record('auto_resume_result', {'success': success, 'message': message}, source)
        if not success or self.mode != Mode.HOLD:
            return []
        restarted = self._restart_unfinished(self._tracks)
        self.mode, self.hold_reason = Mode.NORMAL, ''
        self._record('normal_resumed', {'restarted': restarted, 'after': 'auto_resume'}, 'coordinator')
        return self.tick(now_sec)

    def _hold(self, reason: str) -> list:
        if self.mode == Mode.HOLD:
            return []
        self._hold_from = self.mode
        self.mode = Mode.HOLD
        self.hold_reason = reason
        self._record('hold', {'reason': reason, 'note': '매니저 정지·두 작업장 공급 차단 요청, 위 밸브는 현장 확인'},
                     'coordinator')
        self._seq += 1
        base = f'{self.cfg.run_id}/HOLD'
        return [Command(f'{base}/stop', 'HOLD', CmdKind.STOP_MANAGER, {}),
                Command(f'{base}/cutoff_A', 'HOLD', CmdKind.CUTOFF, {'station_id': 'A',
                                                                     'reason': reason}),
                Command(f'{base}/cutoff_B', 'HOLD', CmdKind.CUTOFF, {'station_id': 'B',
                                                                     'reason': reason})]

    # ---- 관측 판정 ---------------------------------------------------------------------------

    def _observe(self, name: str, value: Mapping[str, Any], t_sec: float, source: str) -> None:
        self._now = max(self._now, t_sec)
        self._seen[name] = _Seen(dict(value), t_sec, source)

    def _fresh(self, name: str, max_age_sec: float) -> Optional[Mapping[str, Any]]:
        seen = self._seen.get(name)
        if seen is None or self._now - seen.t_sec > max_age_sec:
            return None
        return seen.value

    def _stale_reason(self, now_sec: float) -> str:
        """시작한 뒤 반드시 이어져야 하는 관측이 끊겼는지. 매니저 안전 상태는 항상, 작업장 상태는 항상."""
        required = [('safety', self.cfg.safety_max_age_sec),
                    ('station_A', self.cfg.station_max_age_sec), ('station_B',
                                                                  self.cfg.station_max_age_sec)]
        for name, limit in required:
            seen = self._seen.get(name)
            if seen is None:
                if now_sec - self._started_sec() > limit:
                    return f'관측 없음: {name}'
            elif now_sec - seen.t_sec > limit:
                return f'관측 끊김: {name} ({now_sec - seen.t_sec:.1f} s)'
        return ''

    def _started_sec(self) -> float:
        for rec in self.records:
            if rec['event'] == 'run_started':
                return rec['t_sec']
        return self._now

    def _station(self, sid: str) -> Optional[Mapping[str, Any]]:
        return self._fresh(f'station_{sid}', self.cfg.station_max_age_sec)

    def _robot(self, rid: str) -> Optional[Mapping[str, Any]]:
        return self._fresh(f'robot_{rid}', self.cfg.robot_max_age_sec)

    def _check(self, cond: str) -> bool:
        checks: dict = {
            'lift_stopped': lambda: self._motion('lift') == MOTION_STOPPED,
            'master_stopped': lambda: self._motion('master') == MOTION_STOPPED,
            'lift_clear_A': lambda: self._lift_clear('A'),
            'lift_clear_B': lambda: self._lift_clear('B'),
            'pipe_A_connected': lambda: self._station_is('A', 'pipe', PIPE_CONNECTED),
            'pipe_B_connected': lambda: self._station_is('B', 'pipe', PIPE_CONNECTED),
            'A_flowing': lambda: self._station_is('A', 'flow', FLOW_FLOWING),
            'B_flowing': lambda: self._station_is('B', 'flow', FLOW_FLOWING),
            'A_stopped': lambda: self._station_is('A', 'flow', FLOW_STOPPED),
            'lift_stopped_A_stopped': lambda: (self._motion('lift') == MOTION_STOPPED
                                               and self._station_is('A', 'flow', FLOW_STOPPED)),
            'lift_stopped_B_stopped': lambda: (self._motion('lift') == MOTION_STOPPED
                                               and self._station_is('B', 'flow', FLOW_STOPPED)),
            'A_target_reached': lambda: self._target_reached('A'),
            'B_target_reached': lambda: self._target_reached('B'),
            'B_stopped': lambda: self._station_is('B', 'flow', FLOW_STOPPED),
            'pipe_A_disconnected': lambda: self._station_is('A', 'pipe', PIPE_DISCONNECTED),
            'pipe_B_disconnected': lambda: self._station_is('B', 'pipe', PIPE_DISCONNECTED),
            'isolated': self._isolated,
            'leak_cleaned': lambda: bool(self._leak_phases_seen) and
            self._leak_phases_seen[-1] == 'DONE',
            'recovered': self._recovered,
            'lift_stopped_at_initial': self._lift_at_initial,
            'initial_state_ok': self._initial_state_ok,
        }
        check: Callable[[], bool] = checks[cond]
        return bool(check())

    def _motion(self, rid: str) -> str:
        robot = self._robot(rid)
        return robot['motion'] if robot else ''

    def _station_is(self, sid: str, key: str, value: str) -> bool:
        station = self._station(sid)
        return station is not None and station[key] == value

    def _target_reached(self, sid: str) -> bool:
        station = self._station(sid)
        if station is None:
            return False
        volume = station['volume_l']
        reached = isfinite(volume) and volume >= self.cfg.target_fill_l
        if reached and f'{sid}_target_reached' not in self._milestones:
            self._milestones.add(f'{sid}_target_reached')
            self._record(f'{sid}_target_reached', {'volume_l': volume},
                         self._seen[f'station_{sid}'].source)
        return reached

    def _lift_clear(self, sid: str) -> bool:
        robot = self._robot('lift')
        if robot is None or robot.get('xy_m') is None:
            return False                     # 위치를 모르면 이탈로 보지 않는다 (배관은 기다린다)
        sx, sy = self.cfg.station_xy_m[sid]
        x, y = robot['xy_m']
        return hypot(x - sx, y - sy) >= self.cfg.lift_clear_distance_m

    def _lift_at_initial(self) -> bool:
        robot = self._robot('lift')
        if robot is None or robot['motion'] != MOTION_STOPPED:
            return False
        if self.lift_initial_xy_m is None or robot.get('xy_m') is None:
            return True                      # 좌표 비교 불가면 정지만 본다 (보고에 적는다)
        x, y = robot['xy_m']
        ix, iy = self.lift_initial_xy_m
        return hypot(x - ix, y - iy) <= self.initial_tolerance_m

    def _initial_state_ok(self) -> bool:
        """시작 상태: 두 빈 통이 제자리, A·B 비어 있음, 두 공급 정지·배관 접힘, 두 로봇 정지, 안전 CLEAR."""
        self._initial_fail = self._initial_state_problem()
        return not self._initial_fail

    def _initial_state_problem(self) -> str:
        """시작 상태가 아니면 첫 이유 (HOLD 사유에 붙인다). 맞으면 빈 문자열."""
        inventory = self._fresh('inventory', self.cfg.inventory_max_age_sec)
        safety = self._fresh('safety', self.cfg.safety_max_age_sec)
        if inventory is None:
            return 'DB 재고 관측 없음'
        if safety is None or safety['mode'] != SAFETY_CLEAR:
            return '안전 상태 CLEAR 아님'
        tanks = inventory['tanks']
        for tank_id in (self.cfg.tank_a, self.cfg.tank_b):
            tank = tanks.get(tank_id)
            if (tank is None or tank.get('slot') != tank_id
                    or float(tank.get('volume_l', 1e9)) > self.cfg.empty_tank_max_l):
                return f'{tank_id} 가 제자리 빈 통 아님 ({tank})'
        occupied = [k for k, v in tanks.items() if v.get('slot') in ('A', 'B')]
        if occupied:
            return f'A·B 에 이미 통 있음 {occupied}'
        for sid in ('A', 'B'):
            station = self._station(sid)
            if (
                    station is None or station['flow'] != FLOW_STOPPED or station['pipe'] ==
                    PIPE_CONNECTED):
                return f'작업장 {sid} 공급 정지·배관 분리 아님'
        if not self._lift_at_initial():
            return '지게차가 초기 지정 좌표에 정지해 있지 않음'
        if self._motion('master') != MOTION_STOPPED:
            return '마스터 정지 아님'
        return ''

    def _isolated(self) -> bool:
        safety = self._fresh('safety', self.cfg.safety_max_age_sec)
        return (safety is not None and not safety['dispatch_allowed']
                and self._station_is('A', 'flow', FLOW_STOPPED) and self._station_is('B', 'flow',
                                                                                     FLOW_STOPPED)
                and self._motion('lift') == MOTION_STOPPED and
                self._motion('master') == MOTION_STOPPED)

    def _recovered(self) -> bool:
        safety = self._fresh('safety', self.cfg.safety_max_age_sec)
        return (
            safety is not None and safety['mode'] == SAFETY_CLEAR and
            bool(safety['dispatch_allowed']))

    def _record(self, event: str, detail: Mapping[str, Any], source: str) -> None:
        self.records.append({'t_sec': round(self._now, 3), 'event': event, 'source': source,
                             **dict(detail)})

    # ---- 조회 -------------------------------------------------------------------------------

    def step_states(self) -> dict:
        """단계 이름 → 상태 이름 (화면·시험용)."""
        return {sid: t.state.name for sid, t in self._tracks.items()}

    def milestones(self) -> set:
        """관측으로 확인된 기록 이름들."""
        return set(self._milestones)


def config_from_params(params: Mapping[str, Any]) -> DemoConfig:
    """demo_sequence.yaml 의 ros__parameters (또는 같은 이름의 dict) → DemoConfig. 잘못되면 ValueError."""
    base = DemoConfig()
    values: dict = {}
    for name in ('run_id', 'tank_a', 'tank_b'):
        if name in params:
            values[name] = str(params[name])
    for name in ('target_fill_l', 'lift_clear_distance_m', 'command_timeout_sec',
                 'fill_timeout_sec',
                 'gate_timeout_sec', 'confirm_timeout_sec', 'isolate_timeout_sec',
                 'leak_response_timeout_sec',
                 'approval_timeout_sec', 'safety_max_age_sec', 'station_max_age_sec',
                 'robot_max_age_sec',
                 'nav_retry_wait_sec', 'empty_tank_max_l', 'inventory_max_age_sec'):
        if name in params:
            value = float(params[name])
            if not isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} 은(는) 양수여야 합니다: {value}')
            values[name] = value
    for name in ('valve_max_attempts', 'lift_max_attempts'):
        if name in params:
            attempts = int(params[name])
            if attempts < 1:
                raise ValueError(f'{name} 는 1 이상이어야 합니다: {attempts}')
            values[name] = attempts
    if 'nav_max_attempts' in params:
        attempts = int(params['nav_max_attempts'])
        if attempts < 1:
            raise ValueError(f'nav_max_attempts 는 1 이상이어야 합니다: {attempts}')
        values['nav_max_attempts'] = attempts
    if 'auto_resume_max_attempts' in params:
        attempts = int(params['auto_resume_max_attempts'])
        if attempts < 0:
            raise ValueError(f'auto_resume_max_attempts 는 0 이상이어야 합니다: {attempts}')
        values['auto_resume_max_attempts'] = attempts
    if 'auto_resume_settle_sec' in params:
        settle = float(params['auto_resume_settle_sec'])
        if not isfinite(settle) or settle <= 0:
            raise ValueError(f'auto_resume_settle_sec 는 양수여야 합니다: {settle}')
        values['auto_resume_settle_sec'] = settle
    for name in ('finish_cycle', 'resume_after_leak'):
        if name in params:
            if not isinstance(params[name], bool):
                raise ValueError(f'{name} 은(는) true/false 여야 합니다: {params[name]!r}')
            values[name] = params[name]
    if 'nav_wait_codes' in params:
        values['nav_wait_codes'] = tuple(str(c) for c in params['nav_wait_codes'])
    stations = dict(base.station_xy_m)
    for sid in ('A', 'B'):
        key = f'station_{sid.lower()}_xy_m'
        if key in params:
            stations[sid] = _xy(params[key], key)
    values['station_xy_m'] = stations
    for tank in (values.get('tank_a', base.tank_a), values.get('tank_b', base.tank_b)):
        top_valve_id(tank)                   # 형식 검사
    return DemoConfig(**values)


def _xy(value: Any, label: str) -> tuple:
    if len(value) != 2 or not all(isfinite(float(v)) for v in value):
        raise ValueError(f'{label} 은(는) 유한한 [x, y] 여야 합니다: {value!r}')
    return float(value[0]), float(value[1])


def xy_param(value: Any, label: str) -> tuple:
    """[x, y] 파라미터 검사 (노드·재생기에서 지게차 초기점·마스터 홈에 쓴다)."""
    return _xy(value, label)
