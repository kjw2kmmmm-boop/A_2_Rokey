"""주차 브레이크: 멈춘 뒤에만 걸리고 주행 명령이 오면 바로 풀린다 (Isaac 없이)."""
from base_brake import BrakeTimer


def test_holds_only_while_stopped():
    timer = BrakeTimer()
    assert timer.step(0.1)
    timer.command([0.0, 0.2, 0.0])
    assert not timer.step(0.1)
    timer.command([0.0, 0.0, 0.0])
    held = [timer.step(0.1) for _ in range(8)]
    assert not held[0] and held[-1]
    timer.command([0.0, 0.0, -0.05])
    assert not timer.step(0.1)
