"""느린 시뮬레이션용 시간 제한 배율 시험."""
from pathlib import Path

import pytest
from solvent.common.slow_sim import parse_slow_sim, scaled_parameters

CONFIG = Path(__file__).resolve().parent.parent / 'config' / 'leak_response.yaml'


def test_normal_speed_changes_nothing():
    """1 배면 설정 파일 값을 그대로 쓴다."""
    assert scaled_parameters(CONFIG, ['nav_timeout_sec'], parse_slow_sim('1.0')) == {}


def test_scales_only_named_values():
    """고른 값에만 곱한다."""
    assert scaled_parameters(CONFIG, ['verify_timeout_sec'], 8.0) == {'verify_timeout_sec': 160.0}


def test_unknown_name_is_an_error():
    """이름이 바뀌면 조용히 넘어가지 않는다."""
    with pytest.raises(KeyError):
        scaled_parameters(CONFIG, ['no_such_sec'], 2.0)


@pytest.mark.parametrize('text', ['0.5', '0', '-1', '21', 'nan', 'inf'])
def test_rejects_bad_factor(text):
    """제한을 줄이거나 없애는 값은 받지 않는다."""
    with pytest.raises(ValueError):
        parse_slow_sim(text)
