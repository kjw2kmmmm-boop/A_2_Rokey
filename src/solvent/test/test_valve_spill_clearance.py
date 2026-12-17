"""밸브 주행 중 정지점 사이에서도 오염을 밟는지 확인한다."""
import math

from solvent.arm.valve_spill_clearance import clear_motion

BODY = (0.466, 0.395)


def test_valve_path_rejects_spill_between_clear_endpoints():
    spill = ((0.8, -0.2, 1.2, 0.2),)
    assert clear_motion((0, 0, 0), (0, 0, 0), spill, BODY, 0.02)
    assert clear_motion((2, 0, 0), (2, 0, 0), spill, BODY, 0.02)
    assert not clear_motion((0, 0, 0), (2, 0, 0), spill, BODY, 0.02)
    assert clear_motion((0, 0.7, 0), (2, 0.7, 0), spill, BODY, 0.02)


def test_valve_path_considers_turn_at_same_position():
    spill = ((0.57, 0.02, 0.62, 0.06),)
    assert clear_motion((0, 0, 0), (0, 0, 0), spill, BODY, 0.02)
    assert not clear_motion((0, 0, 0), (0, 0, math.pi / 2), spill, BODY, 0.02)
