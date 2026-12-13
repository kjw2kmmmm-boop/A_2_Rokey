"""
Task Manager 파라미터를 읽고 검증한다 (순수 Python, ROS 비의존).

`config/task_manager.yaml`은 ROS `--params-file` 형식이다. 노드는 같은 키를
declare_parameter로 읽고, ROS 없는 Mock 시험은 load_task_config()로 읽는다.
값이 빠졌거나 범위를 벗어나면 기본값으로 바꾸지 않고 ValueError를 낸다.
안전 관련 기한이 조용히 바뀐 채 시작하는 것보다 시작하지 않는 편이 안전하다.
"""

from dataclasses import dataclass, fields
from math import isfinite
from pathlib import Path
from typing import Any, Mapping, Union

import yaml

from ..facility.fill_model import MAX_TANK_VOLUME_L
from ..vision.spill_tracker import MIN_CLEARANCE_M

TASK_CONFIG_FILE = 'task_manager.yaml'
NODE_NAME = 'task_manager'
_ROS_PARAMETERS = 'ros__parameters'


@dataclass(frozen=True)
class TaskConfig:
    """Task Manager 파라미터. 시간은 s, 거리는 m, 횟수는 회다."""

    observation_max_age_sec: float
    cutoff_timeout_sec: float
    cutoff_max_attempts: int
    step_timeout_sec: float
    inspect_source_timeout_sec: float
    tool_ready_timeout_sec: float
    rollback_timeout_sec: float
    cleaning_timeout_sec: float
    reset_timeout_sec: float
    forklift_result_timeout_sec: float
    facility_result_timeout_sec: float
    valve_result_timeout_sec: float
    startup_grace_sec: float
    priority_window_sec: float
    command_timeout_sec: float
    stop_timeout_sec: float
    spill_region_max_age_sec: float
    spill_clearance_m: float
    future_tolerance_sec: float
    nozzle_radius_m: float
    default_leak_cause: str
    valve_close_by: str
    valve_target_max_distance_m: float
    valve_report_min_delay_sec: float
    valve_target_ambiguity_m: float
    closed_event_memory_sec: float
    target_fill_l: float


_INT_FIELDS = frozenset({'cutoff_max_attempts'})
# CV 감지만으로 시작할 수 있는 원인. IBC_BODY는 즉시 HOLD라 기본값으로 쓰지 않는다.
LEAK_CAUSES = ('UNKNOWN', 'SUPPLY_LINE', 'IBC_VALVE', 'TRANSPORT')
# IBC 밸브 폐쇄 확인 방법. robot_report: 마스터 로봇의 누출원 해결 보고(1차),
# action: CloseValve 액션 결과(밸브 각도 확인, 2차 이후)
VALVE_CLOSE_MODES = ('robot_report', 'action')
_TEXT_FIELDS = {'default_leak_cause': LEAK_CAUSES, 'valve_close_by': VALVE_CLOSE_MODES}
# 0을 허용하는 값. 나머지 실수 값은 모두 양수여야 한다.
_NON_NEGATIVE_FIELDS = frozenset({'future_tolerance_sec', 'valve_report_min_delay_sec'})


def _value(name: str, value: Any) -> Union[int, float, str]:
    if name in _TEXT_FIELDS:
        if value not in _TEXT_FIELDS[name]:
            raise ValueError(f'{name}은 {_TEXT_FIELDS[name]} 중 하나여야 합니다: {value!r}')
        return value
    return _number(name, value)


def _number(name: str, value: Any) -> Union[int, float]:
    # bool은 int의 하위 타입이라 숫자 검사에서 따로 막는다.
    if name in _INT_FIELDS:
        if isinstance(value, bool) or not isinstance(value, int) or value < 1:
            raise ValueError(f'{name}은 1 이상의 정수여야 합니다: {value!r}')
        return value
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
        raise ValueError(f'{name}은 유한한 숫자여야 합니다: {value!r}')
    if name in _NON_NEGATIVE_FIELDS:
        if value < 0:
            raise ValueError(f'{name}은 0 이상이어야 합니다: {value!r}')
    elif value <= 0:
        raise ValueError(f'{name}은 0보다 커야 합니다: {value!r}')
    return float(value)


def parse_task_config(data: Any) -> TaskConfig:
    """
    `{task_manager: {ros__parameters: {...}}}` 구조를 검증해 TaskConfig로 만든다.

    키가 빠졌거나, 모르는 키가 있거나, 범위를 벗어나면 ValueError.
    """
    if not isinstance(data, Mapping) or not isinstance(data.get(NODE_NAME), Mapping):
        raise ValueError(f'최상위에 {NODE_NAME} 항목이 없습니다.')
    params = data[NODE_NAME].get(_ROS_PARAMETERS)
    if not isinstance(params, Mapping):
        raise ValueError(f'{NODE_NAME}.{_ROS_PARAMETERS} 항목이 없습니다.')
    names = [field.name for field in fields(TaskConfig)]
    missing = [name for name in names if name not in params]
    unknown = sorted(set(params) - set(names))
    if missing:
        raise ValueError(f'빠진 파라미터: {", ".join(missing)}')
    if unknown:
        raise ValueError(f'알 수 없는 파라미터(오타 확인): {", ".join(unknown)}')
    config = TaskConfig(**{name: _value(name, params[name]) for name in names})
    if config.target_fill_l > MAX_TANK_VOLUME_L:
        raise ValueError(f'target_fill_l은 IBC 용량 {MAX_TANK_VOLUME_L} L 이하여야 합니다: '
                         f'{config.target_fill_l}')
    if config.spill_clearance_m < MIN_CLEARANCE_M:
        raise ValueError(
            f'spill_clearance_m은 안전 최소값 {MIN_CLEARANCE_M} m 이상이어야 합니다: '
            f'{config.spill_clearance_m}')
    return config


def load_task_config(path: Union[str, Path]) -> TaskConfig:
    """YAML 파일을 읽어 검증한다. 파일이 없거나 형식이 틀리면 ValueError."""
    try:
        with open(path, encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'Task Manager 설정을 읽지 못했습니다: {path}: {error}') from error
    return parse_task_config(data)
