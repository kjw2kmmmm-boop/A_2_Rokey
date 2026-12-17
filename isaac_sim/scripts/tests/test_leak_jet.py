"""leak_jet 의 Isaac 없는 계산 시험."""
import math

import pytest

from leak_jet import jet_pose, JET_MIN_OPEN_DEG, should_spray


def test_jet_points_from_valve_to_spill_centre():
    """North 탱크 밸브(5.51)에서 통로 쪽 누출 가운데(4.30)로: -y 방향, 사거리 1.21 m."""
    x, y, z, yaw_deg, reach = jet_pose((4.834, 5.51, 0.527), (4.80, 4.30))
    assert (x, y, z) == (4.834, 5.51, 0.527)
    assert yaw_deg == pytest.approx(math.degrees(math.atan2(-1.21, -0.034)))
    assert reach == pytest.approx(math.hypot(1.21, 0.034))
    south = jet_pose((4.834, 1.49, 0.527), (4.80, 2.70))[3]
    assert abs(south - 90.0) < 2.0


def test_spray_only_when_opened_enough():
    """팀원 규칙: 33° 보다 덜 열리면 뿜지 않는다 (잠그는 중 33° 아래로 내려가면 멈춘다)."""
    assert not should_spray(0.0) and not should_spray(JET_MIN_OPEN_DEG - 0.1)
    assert should_spray(JET_MIN_OPEN_DEG) and should_spray(90.0)


def test_same_place_does_not_give_zero_range():
    assert jet_pose((1.0, 1.0, 0.5), (1.0, 1.0))[4] > 0.0
