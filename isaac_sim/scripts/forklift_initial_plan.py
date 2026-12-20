"""지게차 초기 지정 좌표(lift_initial) 주행 계획 (순수 Python, Isaac 없음).

demo_sequence는 B 하역 뒤 `/lift/step`에 action='drive', target='lift_initial'을 보낸다.
팀 Drive(_TeamDrive)는 칸 이름만 받아 이 단계를 거부하므로, 짐 없는 상태에서만 허용하는
전용 주행으로 기존 execute 전에 가로챈다. 좌표·방향은 설정(isaac_sim/config/forklift_initial.yaml)
에서 읽고 기본값은 solvent/config/demo_sequence.yaml과 같은 값이다.

계획은 기존 drive 단계와 같은 원리다: 칸 차로 안에 있으면 통로 중심선까지 후진하고,
통로를 따라 목표 x까지 간 뒤 지정 방향으로 선다. 실제 실행은 _TeamDrive가
forklift_cycle의 _retreat/_go_to_initial 원자 동작으로 옮긴다.
"""
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Mapping, Optional, Sequence

try:
    from .forklift_transfer_plan import AISLE_CENTER_Y_M, needs_retreat
except ImportError:  # 시험처럼 scripts 폴더를 직접 sys.path에 넣은 경우
    from forklift_transfer_plan import AISLE_CENTER_Y_M, needs_retreat

INITIAL_TARGET = 'lift_initial'
# 좌표는 지게차 몸통(/lift/robot_pose 로 나가는 body) 위치다. 주행은 축 기준이라 BODY_TO_AXLE_M 으로 바꾼다.
DEFAULT_X_M = 2.0                # N_1·S_1 회전점 서쪽, 통로 중심선 위 (사용자 결정 2026-12-18)
DEFAULT_Y_M = 3.5
DEFAULT_YAW_RAD = 0.0            # 동쪽: N_1 으로 바로 돌 수 있게. demo_sequence.yaml 과 같게
BODY_TO_AXLE_M = 0.65            # forklift_cycle._snapshot 의 몸통→축 거리 (m, 전방)
POSE_TOLERANCE_M = 0.01          # 명령 좌표가 설정 초기 좌표와 허용되는 차이 (m)
CONFIG_RELATIVE_PATH = Path('isaac_sim') / 'config' / 'forklift_initial.yaml'


@dataclass(frozen=True)
class InitialPose:
    """지게차 초기 지정 좌표 (m, rad)."""

    x_m: float = DEFAULT_X_M
    y_m: float = DEFAULT_Y_M
    yaw_rad: float = DEFAULT_YAW_RAD


def _finite(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{label}은(는) 숫자여야 합니다: {value!r}')
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f'{label}은(는) 유한한 값이어야 합니다: {value!r}')
    return number


def pose_from_config(data: Optional[Mapping]) -> InitialPose:
    """설정 dict → InitialPose. 없는 키는 기본값, 잘못된 값은 ValueError."""
    values = dict(data or {})
    return InitialPose(
        _finite(values.get('lift_initial_x_m', DEFAULT_X_M), 'lift_initial_x_m'),
        _finite(values.get('lift_initial_y_m', DEFAULT_Y_M), 'lift_initial_y_m'),
        _finite(values.get('lift_initial_yaw_rad', DEFAULT_YAW_RAD), 'lift_initial_yaw_rad'))


def load_initial_pose(path) -> InitialPose:
    """yaml 파일에서 초기 좌표를 읽는다. 파일이 없으면 기본값."""
    path = Path(path)
    if not path.is_file():
        return InitialPose()
    import yaml
    with path.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if data is not None and not isinstance(data, Mapping):
        raise ValueError(f'초기 좌표 설정은 매핑이어야 합니다: {path}')
    return pose_from_config(data)


def pose_for_repo(repo) -> InitialPose:
    """repo 루트 기준 기본 설정 파일의 초기 좌표 (없으면 기본값)."""
    return load_initial_pose(Path(repo) / CONFIG_RELATIVE_PATH)


def validate_initial_drive(*, pose: InitialPose, x_m, y_m, carrying_tank: Optional[str] = None,
                           loaded_tank: Optional[str] = None, active_tank: Optional[str] = None,
                           tolerance_m: float = POSE_TOLERANCE_M) -> None:
    """
    lift_initial drive 명령이 지금 받아도 되는지 검사한다. 안 되면 ValueError.

    carrying_tank: 이송 중 포크에 실려 있어야 하는 탱크 (TransferSequence.carrying()).
    loaded_tank: 실제 포크에 실린 탱크 (_load()). active_tank: 진행 중인 이송의 탱크.
    """
    if active_tank:
        raise ValueError(f'이송({active_tank})이 진행 중이라 lift_initial 주행을 받을 수 없습니다.')
    carried = carrying_tank or loaded_tank
    if carried:
        raise ValueError(f'짐({carried})을 싣고 있어 lift_initial 주행을 거부합니다.')
    goal_x, goal_y = _finite(x_m, '목표 x_m'), _finite(y_m, '목표 y_m')
    if math.hypot(goal_x - pose.x_m, goal_y - pose.y_m) > tolerance_m:
        raise ValueError(
            f'lift_initial 목표({goal_x:.3f}, {goal_y:.3f})가 설정 초기 좌표'
            f'({pose.x_m:.3f}, {pose.y_m:.3f})와 다릅니다.')


def plan_initial_drive(axle_xy: Sequence[float], heading_xy: Sequence[float],
                       pose: InitialPose) -> tuple:
    """
    지금 자리에서 초기 좌표까지의 원자 단계 목록을 돌려준다.

    단계 형식: ('retreat', (x_m, y_m)) | ('go_to_initial', (x_m, AISLE_CENTER_Y_M), yaw_deg)
    retreat 목표는 forklift_cycle._retreat와 같은 계산(현재 방향으로 중심선까지 후진)이다.
    통로 주행과 마지막 회전은 _go_to_initial이 _go_to_slot과 같은 방식으로 수행한다.
    """
    axle_x, axle_y = float(axle_xy[0]), float(axle_xy[1])
    forward_x, forward_y = float(heading_xy[0]), float(heading_xy[1])
    steps = []
    if needs_retreat(axle_y, AISLE_CENTER_Y_M):
        if abs(forward_y) < 1e-9:
            raise ValueError('통로로 후진할 방향(전방 y 성분)이 없습니다.')
        distance = (axle_y - AISLE_CENTER_Y_M) / forward_y
        steps.append(('retreat', (axle_x - distance * forward_x, AISLE_CENTER_Y_M)))
    axle_goal_x = pose.x_m + BODY_TO_AXLE_M * math.cos(pose.yaw_rad)
    steps.append(('go_to_initial', (axle_goal_x, AISLE_CENTER_Y_M), math.degrees(pose.yaw_rad)))
    return tuple(steps)

