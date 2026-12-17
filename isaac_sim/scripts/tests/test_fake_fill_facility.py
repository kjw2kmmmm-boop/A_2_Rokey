"""fake_fill_facility: 배관·주입 흉내와 탱크 단계."""
import pytest
from fake_fill_facility import (
    FakeFillFacility, PHASE_DISCONNECTED, PHASE_EMPTY, PHASE_FULL, PHASE_IN_TRANSIT, PHASE_PLACED, PHASE_RETURNED,
)

TANKS = ('N_1', 'N_2', 'N_3', 'S_1', 'S_2', 'S_3')


class _Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


def _run(facility, clock, seconds, step=0.5):
    end = clock.now + seconds
    while clock.now < end:
        clock.now += step
        facility.advance()


def test_full_cycle_phases():
    clock = _Clock()
    facility = FakeFillFacility(clock, TANKS)
    facility.advance()
    assert facility.tank_phase('S_1', 'S_1') == PHASE_EMPTY          # 시작 확인 전에는 빈 것으로 보인다
    assert facility.release_prefilled() and not facility.release_prefilled()
    assert facility.tank_phase('S_1', 'S_1') == PHASE_RETURNED
    assert facility.tank_phase('N_1', 'carrier') == PHASE_IN_TRANSIT
    facility.connect('A', 'N_1')
    assert facility.observation('A')[1] is None and facility.connected_tank('A') is None
    _run(facility, clock, 3.0)
    assert facility.connected_tank('A') == 'N_1' and facility.tank_phase('N_1', 'A') == PHASE_PLACED
    facility.begin_fill('A', 'N_1', 900.0)
    _run(facility, clock, 10.0)
    flowing, connected, volume, remaining = facility.observation('A')
    assert flowing and connected and volume == pytest.approx(450.0) and remaining == pytest.approx(10.0)
    _run(facility, clock, 10.0)
    assert not facility.flowing('A') and facility.volumes['N_1'] == 900.0
    assert facility.tank_phase('N_1', 'A') == PHASE_FULL
    facility.fold('A')
    _run(facility, clock, 3.0)
    assert facility.folded('A') and facility.tank_phase('N_1', 'A') == PHASE_DISCONNECTED
    assert facility.tank_phase('N_1', 'N_1') == PHASE_RETURNED


def test_cutoff_keeps_volume_and_refill_continues():
    clock = _Clock()
    facility = FakeFillFacility(clock, TANKS)
    facility.advance()
    facility.connect('B', 'N_2')
    _run(facility, clock, 3.0)
    facility.begin_fill('B', 'N_2', 900.0)
    _run(facility, clock, 5.0)
    facility.stop('B')
    assert not facility.flowing('B') and facility.volumes['N_2'] == pytest.approx(225.0)
    facility.begin_fill('B', 'N_2', 900.0)
    _run(facility, clock, 15.0)
    assert facility.volumes['N_2'] == pytest.approx(900.0)


def test_rejects_wrong_operations():
    clock = _Clock()
    facility = FakeFillFacility(clock, TANKS)
    with pytest.raises(ValueError):
        facility.begin_fill('A', 'N_1', 900.0)          # 연결 전
    facility.connect('A', 'N_1')
    with pytest.raises(ValueError):
        facility.connect('A', 'N_2')                    # 움직이는 중
    with pytest.raises(ValueError):
        FakeFillFacility(clock, ('N_1',))               # 미리 채울 S 가 목록에 없음
