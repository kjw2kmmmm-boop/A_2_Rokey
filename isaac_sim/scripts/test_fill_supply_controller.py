"""Isaac 실행 스텝 공급 제어의 A/B 독립성과 차단 후 잔량을 검증한다."""

from isaac_sim.scripts.fill_supply_controller import StationSupply, SupplyState

import pytest


def test_cutoff_observation_follows_step_and_preserves_volume() -> None:
    """A만 차단하고, 정지 확인 이후 명시적으로 잔량 주입을 재개한다."""
    first = StationSupply('A')
    second = StationSupply('B')
    for station in (first, second):
        assert station.observe().state is SupplyState.UNKNOWN
        station.step(0.1, pipe_connected=True)
        station.begin_fill(pipe_connected=True)
        assert station.step(30.0, pipe_connected=True).volume_l == 300.0

    first.request_cutoff()
    assert first.observe().state is SupplyState.FLOWING
    with pytest.raises(ValueError):
        first.begin_fill(pipe_connected=True)
    cutoff = first.step(1.0, pipe_connected=True)
    assert cutoff.state is SupplyState.STOPPED and cutoff.volume_l == 300.0
    assert second.step(1.0, pipe_connected=True).volume_l == 310.0

    first.begin_fill(pipe_connected=True)
    finished = first.step(60.0, pipe_connected=True)
    assert finished.state is SupplyState.STOPPED and finished.volume_l == 900.0


def test_missing_pipe_observation_stops_supply_without_automatic_restart() -> None:
    """연결 확인이 사라지면 주입을 멈추고 연결 복구만으로 재개하지 않는다."""
    station = StationSupply('A')
    station.step(1.0, pipe_connected=None)
    with pytest.raises(ValueError):
        station.begin_fill(pipe_connected=False)
    station.begin_fill(pipe_connected=True)
    assert station.step(1.0, pipe_connected=None).state is SupplyState.STOPPED
    assert station.step(1.0, pipe_connected=True).volume_l == 0.0
