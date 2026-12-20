"""질량 고정 순수 함수: 질량 배분 계획과 IBC 루트 후보 판정 (Isaac 없이).

실행: cd isaac_sim/scripts && python3 -m pytest tests/test_physics_utils_mass.py -q
stage를 실제로 읽고 쓰는 함수(read_rigid_mass_kg, apply_fixed_mass_kg)는 pxr이 필요해
여기서는 검사하지 못한다. 배분 계산과 경로 판정까지가 오프라인 경계다.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from isaac_common.physics_utils import ibc_root_candidates, plan_fixed_mass  # noqa: E402


def test_plan_fixed_mass_single_rigid():
    root, children = plan_fixed_mass(1032.0, [], 60.0)
    assert root == pytest.approx(60.0)
    assert children == []


def test_plan_fixed_mass_scales_proportionally():
    # 빈 IBC 예: 본체 59.73 + 손잡이 링크들. 합을 60으로 맞추되 비율은 유지한다.
    root, children = plan_fixed_mass(59.73, [0.15, 0.12], 60.0)
    assert root + sum(children) == pytest.approx(60.0)
    assert children[0] / children[1] == pytest.approx(0.15 / 0.12)
    assert root == pytest.approx(59.73 * 60.0 / 60.0)


def test_plan_fixed_mass_scales_down_fill_mass():
    root, children = plan_fixed_mass(1031.73, [0.15, 0.12], 60.0)
    assert root + sum(children) == pytest.approx(60.0)
    assert root < 60.0


def test_plan_fixed_mass_no_old_mass_puts_all_on_root():
    root, children = plan_fixed_mass(0.0, [0.0, 0.0], 60.0)
    assert root == 60.0
    assert children == [0.0, 0.0]


@pytest.mark.parametrize('args', [
    (60.0, [], 0.0), (60.0, [], -1.0), (60.0, [], float('nan')),
    (-1.0, [], 60.0), (60.0, [-0.1], 60.0), (60.0, [], float('inf')),
])
def test_plan_fixed_mass_rejects_bad_values(args):
    with pytest.raises(ValueError):
        plan_fixed_mass(*args)


def test_ibc_root_candidates_warehouse_paths():
    paths = [
        '/World/IBC/Storage/North_1',
        '/World/IBC/Storage/North_1/Base',      # 자식은 루트가 아니다
        '/World/IBC/Storage/South_4',
        '/World/IBC/Filling/North_4',
        '/World/IBC/Filling/South_4',
        '/World/IBC/Storage',                    # 컨테이너 자체는 제외
        '/World/Forklift/body',
    ]
    assert ibc_root_candidates(paths) == [
        '/World/IBC/Filling/North_4',
        '/World/IBC/Filling/South_4',
        '/World/IBC/Storage/North_1',
        '/World/IBC/Storage/South_4',
    ]


def test_ibc_root_candidates_single_tank_asset():
    assert ibc_root_candidates(['/World/IBC/Base', '/World/IBC/TopHandle']) == ['/World/IBC/Base']
