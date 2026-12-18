"""지게차 허용오차·재시도·중단 기준의 기본값과 설정 로딩 (순수 Python, Isaac 없음).

기본값은 config 化 이전 코드 상수와 똑같이 둔다. 설정 파일
(isaac_sim/config/forklift_tolerances.yaml)이 있으면 그 스칼라 값으로 덮고,
파일이 없으면 기본값으로 동작한다. 시험용 설정은 환경 변수
FORKLIFT_TOLERANCE_CONFIG 로 가리킬 수 있다 (넓은 범위 시험 실행기 참조).

보정/중단 구분: 최종 허용치(final) 안에 들면 통과, recover 이하이면
후진·재정렬로 되돌릴 수 있는 구간, abort 를 넘으면 중단한다.
기본 설정에서는 recover = abort 로 두어 기존 동작을 그대로 유지한다.
"""
import math
import os
from pathlib import Path

# config 化 전 코드에서 쓰던 값과 동일하게 둔다 (기본값 변경 금지).
DEFAULT_TOLERANCES = {
    'turn_tolerance_deg': 2.0,
    'turn_speed_far': 0.075,
    'turn_speed_near': 0.035,
    'turn_speed_fine': 0.02,
    'turn_fine_deg': 5.0,
    'turn_abort_displacement_m': 0.28,
    # 오차 판정 전에 차량이 멈춘 뒤 기다리는 정착 시간 (s). 신규 설정.
    'settle_sec': 2.0,
    'dock_axle_to_pallet_m': 0.74,
    'dock_final_lateral_m': 0.02,
    'dock_final_heading_deg': 1.0,
    'dock_gate_lateral_m': 0.02,
    'dock_gate_heading_deg': 1.5,
    'dock_fork_contact_remaining_m': 1.0,
    'dock_gate_margin_m': 0.05,
    'dock_pallet_present_m': 0.16,
    'dock_abort_lateral_m': 0.15,
    'dock_abort_heading_deg': 12.0,
    # 보정 가능 구간 상한 (기본값은 중단 기준과 같아 기존 동작 유지).
    'dock_recover_lateral_m': 0.15,
    'dock_recover_heading_deg': 12.0,
    'dock_backoff_m': 0.6,
    'dock_aisle_center_y_m': 3.5,
    'dock_aisle_clearance_m': 0.1,
    'dock_max_attempts': 3,
    'dock_min_speed': 0.02,
    'dock_max_speed': 0.08,
    'dock_stop_m': 0.005,
    'dock_control_period_s': 0.05,
    'dock_pass_timeout_s': 60.0,
    'aisle_max_speed': 0.14,
    'aisle_approach_deg': 8.0,
    'aisle_abort_lateral_m': 0.5,
    'aisle_abort_heading_deg': 15.0,
    'steer_settle_tolerance_deg': 3.0,
    'steer_settle_timeout_s': 5.0,
    # 단계 재시도 횟수 (첫 시도 외 추가 시도). 도킹 내부 시도(dock_max_attempts)와 별개.
    'max_retries': 2,
    # 짐이 있을 때 재시도 허용 기준: 포크-탱크 상대 위치 오프셋(m).
    # 기존 적재 판정(_TeamDrive._load)의 0.10 m 와 같은 값.
    'loaded_retry_max_fork_tank_offset_m': 0.10,
    # 짐이 있을 때 재시도 허용 기준: 탱크 기울기(deg). 신규 설정이라 시험으로 확정 필요.
    'loaded_retry_max_tank_tilt_deg': 5.0,
    # 느린 재시도 때 리프트를 쪼개는 구간 수 (평상시 41구간의 약 2배).
    'loaded_retry_lift_steps': 81,
    # 마스터 로봇과의 정지거리 (m). clear 는 stop 보다 크게 둔다 (히스테리시스).
    'robot_stop_m': 1.8,
    'robot_clear_m': 2.1,
    'slot_turn_shift_m': 0.15,
    'aisle_turn_abort_displacement_m': 0.5,
    'slot_turn_shift_max_m': 0.3,
    'slot_tolerance_m': 0.02,
}

CONFIG_ENV_VAR = 'FORKLIFT_TOLERANCE_CONFIG'
# 이 파일: isaac_sim/robot/forklift/forklift_tolerances.py
DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / 'config' / 'forklift_tolerances.yaml'

UNLOADED_RETRY_STAGES = frozenset({'align_pickup', 'insert_forks', 'drive'})
LOADED_RETRY_STAGES = frozenset({'lift', 'lower', 'drive'})


def _mini_yaml_scalars(text):
    """PyYAML 이 없을 때 쓰는 최소 파서: 들여쓰기 없는 스칼라 key: value 줄만 읽는다."""
    values = {}
    for line in text.splitlines():
        if not line.strip() or line[0] in ' \t' or line.lstrip().startswith('#'):
            continue
        key, sep, raw = line.partition(':')
        if not sep:
            continue
        raw = raw.split('#', 1)[0].strip()
        if not raw or raw.startswith(('[', '{', '|', '>', '"', "'")):
            continue
        try:
            values[key.strip()] = float(raw) if ('.' in raw or 'e' in raw.lower()) else int(raw)
        except ValueError:
            if raw in ('true', 'false'):
                values[key.strip()] = raw == 'true'
    return values


def _read_scalars(path):
    """설정 파일에서 스칼라 항목만 읽어 dict 로 돌려준다. 없으면 빈 dict."""
    path = Path(path)
    if not path.is_file():
        return {}
    text = path.read_text(encoding='utf-8')
    try:
        import yaml
        data = yaml.safe_load(text)
    except ImportError:
        data = _mini_yaml_scalars(text)
    if not isinstance(data, dict):
        return {}
    return {str(k): v for k, v in data.items()
            if isinstance(v, (int, float, bool)) and not isinstance(v, str)}


def validate_tolerances(tolerances):
    """설정 조합이 안전한지 확인한다. 어긋나면 ValueError (호출자가 중단/보고)."""
    for key, value in tolerances.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'허용오차 설정이 숫자가 아닙니다: {key}={value!r}')
        if not math.isfinite(float(value)):
            raise ValueError(f'허용오차 설정이 유한하지 않습니다: {key}={value!r}')
    if tolerances['robot_clear_m'] <= tolerances['robot_stop_m']:
        raise ValueError('robot_clear_m 은 robot_stop_m 보다 커야 합니다 '
                         f"(stop={tolerances['robot_stop_m']}, clear={tolerances['robot_clear_m']})")
    for axis in ('lateral', 'heading'):
        final = tolerances[f'dock_final_{axis}_m' if axis == 'lateral'
                            else f'dock_final_{axis}_deg']
        recover = tolerances[f'dock_recover_{axis}_m' if axis == 'lateral'
                              else f'dock_recover_{axis}_deg']
        abort = tolerances[f'dock_abort_{axis}_m' if axis == 'lateral'
                            else f'dock_abort_{axis}_deg']
        if not final <= recover <= abort:
            raise ValueError(f'도킹 허용치 순서가 어긋납니다 ({axis}): '
                             f'final={final} <= recover={recover} <= abort={abort} 여야 합니다')
    if tolerances['aisle_turn_abort_displacement_m'] < tolerances['turn_abort_displacement_m']:
        raise ValueError('aisle_turn_abort_displacement_m 은 turn_abort_displacement_m 이상이어야 합니다')
    if tolerances['settle_sec'] < 0:
        raise ValueError(f"settle_sec 은 0 이상이어야 합니다: {tolerances['settle_sec']}")
    if int(tolerances['max_retries']) < 0:
        raise ValueError(f"max_retries 는 0 이상이어야 합니다: {tolerances['max_retries']}")
    if tolerances['turn_tolerance_deg'] <= 0:
        raise ValueError(f"turn_tolerance_deg 는 양수여야 합니다: {tolerances['turn_tolerance_deg']}")
    return tolerances


def load_tolerances(path=None, *, base=None):
    """기본값에 설정 파일(또는 base dict) 스칼라를 덮어 완성된 허용오차 dict 를 돌려준다.

    path 를 생략하면 환경 변수 FORKLIFT_TOLERANCE_CONFIG, 없으면 기본 설정 파일을 쓴다.
    파일이 없으면 기본값만으로 동작한다 (기존 상수와 동일).
    """
    merged = dict(DEFAULT_TOLERANCES)
    if base:
        merged.update(base)
    if path is None:
        env_path = os.environ.get(CONFIG_ENV_VAR)
        path = Path(env_path) if env_path else DEFAULT_CONFIG_PATH
    merged.update(_read_scalars(path))
    return validate_tolerances(merged)


def classify_dock_error(lateral_m, heading_deg, tolerances):
    """도킹 최종 오차를 'ok' / 'recover' / 'abort' 로 나눈다 (경계값 포함)."""
    if (abs(lateral_m) <= tolerances['dock_final_lateral_m']
            and abs(heading_deg) <= tolerances['dock_final_heading_deg']):
        return 'ok'
    if (abs(lateral_m) <= tolerances['dock_recover_lateral_m']
            and abs(heading_deg) <= tolerances['dock_recover_heading_deg']):
        return 'recover'
    return 'abort'


def stage_retry_allowed(*, stage, loaded, retries_done, tolerances,
                        fork_tank_offset_m=None, tank_tilt_deg=None):
    """단계 실패 뒤 재시도해도 되는지 판단한다. (허용 여부, 이유 문자열)를 돌려준다.

    짐이 없으면 align_pickup/insert_forks/drive 만, 짐이 있으면 lift/lower/drive 만
    허용한다. 짐이 있을 때는 포크-탱크 상대 오프셋과 탱크 기울기를 재서 설정 기준
    안에 들 때만 허용하고, 측정값이 없으면 재시도하지 않는다 (안전 쪽).
    """
    if retries_done >= int(tolerances['max_retries']):
        return False, 'max_retries_exceeded'
    if loaded:
        if stage not in LOADED_RETRY_STAGES:
            return False, 'stage_not_retryable_loaded'
        if fork_tank_offset_m is None or tank_tilt_deg is None:
            return False, 'loaded_measure_missing'
        if abs(fork_tank_offset_m) > tolerances['loaded_retry_max_fork_tank_offset_m']:
            return False, 'fork_tank_offset_exceeded'
        if abs(tank_tilt_deg) > tolerances['loaded_retry_max_tank_tilt_deg']:
            return False, 'tank_tilt_exceeded'
        return True, 'loaded_within_limits'
    if stage not in UNLOADED_RETRY_STAGES:
        return False, 'stage_not_retryable_unloaded'
    return True, 'unloaded_backoff_retry'


def tilt_deg_from_up(up_xyz):
    """월드 좌표에서 탱크 위쪽 벡터가 연직과 이루는 각도 (deg)."""
    norm = math.hypot(math.hypot(up_xyz[0], up_xyz[1]), up_xyz[2])
    if not norm > 0.0:
        raise ValueError('위쪽 벡터가 0입니다')
    cos_z = max(-1.0, min(1.0, float(up_xyz[2]) / norm))
    return math.degrees(math.acos(cos_z))
