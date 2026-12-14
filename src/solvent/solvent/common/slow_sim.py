"""
느린 시뮬레이션에서 실제 시간(wall clock) 제한을 늘린다. launch 파일에서 쓴다.

창 없는 Isaac 을 하나 더 띄우면 시뮬레이션이 실제의 1/8 속도로 간다. 실제 시간으로 재는 제한을 그대로 두면
정상인 동작도 시간 초과로 멈춘다. 설정 파일은 고치지 않고 실행할 때만 곱한다. 실제 로봇은 항상 1.0 이다.
"""
from pathlib import Path
from typing import Iterable

import yaml


def parse_slow_sim(text: str) -> float:
    """launch 인자를 읽는다. 1 이상 20 이하가 아니면 ValueError (제한을 줄이거나 사실상 없애지 않게)."""
    factor = float(text)
    if not 1.0 <= factor <= 20.0:
        raise ValueError(f'slow_sim 은 1~20: {text}')
    return factor


def scaled_parameters(config: Path, names: Iterable[str], factor: float) -> dict:
    """설정 파일의 names 값에 factor 를 곱해 돌려준다. factor 가 1 이면 빈 dict. 이름이 없으면 KeyError."""
    if factor == 1.0:
        return {}
    (node,) = yaml.safe_load(config.read_text(encoding='utf-8')).values()
    return {name: float(node['ros__parameters'][name]) * factor for name in names}
