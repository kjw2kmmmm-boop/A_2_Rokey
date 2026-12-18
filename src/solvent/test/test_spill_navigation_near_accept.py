"""Nav2 가 목표 몇 cm 앞에서 끝났을 때 접근을 도착으로 인정하는지, 정지 확인된 실패를 잠그지 않는지."""
from types import SimpleNamespace

import pytest
from solvent.nav.spill_navigation_node import SpillNavigationNode


def _node(near_m: float, actual=(3.87, 2.49, 0.24), clear=True, nav_error='nav timeout or recovery limit'):
    node = SpillNavigationNode.__new__(SpillNavigationNode)
    node.xy_tolerance_m, node.nav_near_accept_m = 0.04, near_m
    node.calls = []
    node.pose_msg = lambda p: p

    def action(key, goal):
        node.calls.append(key)
        if nav_error:
            raise RuntimeError(nav_error)
    node.action = action
    node.cancel_confirmed = lambda: node.calls.append('cancel')
    node.settle = lambda monitor=True: True
    node.pose = lambda: actual
    node.clearance_problem = lambda a, b, extra=0.0: None if clear else 'too close'
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warn=lambda *_: None)
    return node


GOAL = (3.84, 2.42, 0.235)


def test_near_goal_after_nav_timeout_is_accepted_for_approach():
    node = _node(0.12)
    node.navigate(GOAL, near_accept=True)
    assert node.calls == ['nav', 'cancel']


@pytest.mark.parametrize('near_m, near_accept, actual, clear, error', [
    (0.0, True, (3.87, 2.49, 0.0), True, 'nav timeout or recovery limit'),      # 꺼짐
    (0.12, False, (3.87, 2.49, 0.0), True, 'nav timeout or recovery limit'),    # 접근이 아님 (홈 등)
    (0.12, True, (3.60, 2.49, 0.0), True, 'nav timeout or recovery limit'),     # 너무 멂
    (0.12, True, (3.87, 2.49, 0.0), False, 'nav timeout or recovery limit'),    # 멈춘 자리가 부딪힘
    (0.12, True, (3.87, 2.49, 0.0), True, 'Current footprint clearance violated: x'),  # 안전 실패
])
def test_near_accept_keeps_failing_otherwise(near_m, near_accept, actual, clear, error):
    node = _node(near_m, actual, clear, error)
    with pytest.raises(RuntimeError):
        node.navigate(GOAL, near_accept=near_accept)


def test_success_path_unchanged():
    node = _node(0.12, actual=(3.85, 2.42, 0.2), nav_error='')
    node.navigate(GOAL)
    assert node.calls == ['nav']
    node = _node(0.12, actual=(3.90, 2.42, 0.2), nav_error='')
    with pytest.raises(RuntimeError, match='Position tolerance'):
        node.navigate(GOAL)                       # 정상 종료면 예전 허용 오차 그대로

