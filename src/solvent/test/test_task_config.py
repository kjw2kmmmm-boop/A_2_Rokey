"""Task Manager 설정 파일 로드와 검증을 확인한다."""

import copy
from pathlib import Path

import pytest

from solvent.task_manager.safety_supervisor import SafetySupervisor
from solvent.task_manager.task_config import (
    load_task_config,
    NODE_NAME,
    parse_task_config,
    TASK_CONFIG_FILE,
)
from solvent.vision.spill_tracker import SpillTracker
import yaml

CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config' / TASK_CONFIG_FILE


def raw_config() -> dict:
    with open(CONFIG_PATH, encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def with_param(name: str, value) -> dict:
    data = copy.deepcopy(raw_config())
    data[NODE_NAME]['ros__parameters'][name] = value
    return data


def test_repository_config_builds_supervisor_and_tracker() -> None:
    """저장소의 yaml로 감독기와 추적기를 실제로 만들 수 있다."""
    config = load_task_config(CONFIG_PATH)
    SafetySupervisor(
        'run', ('A', 'B'), ('master', 'forklift'), 'forklift', 0.0,
        config.observation_max_age_sec, config.cutoff_timeout_sec,
        config.cutoff_max_attempts, config.step_timeout_sec, config.priority_window_sec,
        rollback_timeout_sec=config.rollback_timeout_sec,
        cleaning_timeout_sec=config.cleaning_timeout_sec)
    SpillTracker('run', 'map', config.spill_region_max_age_sec,
                 config.spill_clearance_m, config.future_tolerance_sec)
    assert config.priority_window_sec == 15.0
    assert isinstance(config.cutoff_max_attempts, int)


@pytest.mark.parametrize('name, value', [
    ('observation_max_age_sec', 0),
    ('cutoff_timeout_sec', -1.0),
    ('step_timeout_sec', float('nan')),
    ('cleaning_timeout_sec', float('inf')),
    ('command_timeout_sec', '300'),
    ('stop_timeout_sec', True),
    ('cutoff_max_attempts', 0),
    ('cutoff_max_attempts', 2.0),
    ('future_tolerance_sec', -0.1),
    ('spill_clearance_m', 0.05),
    ('default_leak_cause', 'IBC_BODY'),
    ('default_leak_cause', 'ibc_valve'),
    ('valve_close_by', 'robot'),
])
def test_invalid_values_are_rejected(name, value) -> None:
    """범위 밖·타입 오류·안전 최소값 미만은 기본값으로 바꾸지 않고 거부한다."""
    with pytest.raises(ValueError):
        parse_task_config(with_param(name, value))


def test_zero_future_tolerance_is_allowed() -> None:
    assert parse_task_config(with_param('future_tolerance_sec', 0)).future_tolerance_sec == 0.0


def test_missing_and_unknown_keys_are_rejected() -> None:
    data = raw_config()
    del data[NODE_NAME]['ros__parameters']['step_timeout_sec']
    with pytest.raises(ValueError, match='step_timeout_sec'):
        parse_task_config(data)
    with pytest.raises(ValueError, match='cutof_timeout_sec'):
        parse_task_config(with_param('cutof_timeout_sec', 3.0))


@pytest.mark.parametrize('data', [None, [], {}, {NODE_NAME: {}}, {NODE_NAME: {'x': 1}}])
def test_bad_structure_is_rejected(data) -> None:
    with pytest.raises(ValueError):
        parse_task_config(data)


def test_unreadable_file_is_value_error(tmp_path) -> None:
    with pytest.raises(ValueError):
        load_task_config(tmp_path / 'missing.yaml')
    broken = tmp_path / 'broken.yaml'
    broken.write_text('task_manager: [', encoding='utf-8')
    with pytest.raises(ValueError):
        load_task_config(broken)
