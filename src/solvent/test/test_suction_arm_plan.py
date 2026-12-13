"""suction_arm_plan (수직 흡입 팔 경로) 오프라인 시험."""
from pathlib import Path

import numpy as np
import pytest
from solvent.arm.m0609_kinematics import ArmModel, make_pose
from solvent.arm.suction_arm_plan import (
    plan_suction, spill_in_base, SuctionOptions, tcp_height_m,
)
from solvent.arm.valve_close_plan import arm_collides, PlanOptions
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(scope='module')
def arm():
    """팀 설정(amr_control.yaml)으로 만든 팔 모델과 접는 자세, IK 시작값."""
    raw = yaml.safe_load((CONFIG / 'amr_control.yaml').read_text(encoding='utf-8'))
    params = raw['amr_control_node']['ros__parameters']
    model = ArmModel(make_pose(params['arm_mount_xyz_m']), tcp_offset_m=params['tcp_offset_m'])
    return model, params['home_joints_rad'], np.array(params['ik_seeds_rad']).reshape(-1, 6)


def _options():
    raw = yaml.safe_load((CONFIG / 'suction_arm.yaml').read_text(encoding='utf-8'))
    params = raw['suction_arm']['ros__parameters']
    options = SuctionOptions(**{k: (tuple(v) if isinstance(v, list) else v)
                                for k, v in params.items() if k != 'floor_z_m'})
    return options, params['floor_z_m']


@pytest.mark.parametrize('floor_z', [0.0, -0.026])
@pytest.mark.parametrize('spill_xy', [(0.675, 0.0), (0.65, 0.0), (0.70, 0.0),
                                      (0.675, 0.1), (0.675, -0.1)])
def test_suction_reaches_floor_in_work_window(arm, floor_z, spill_xy):
    """청소 자리(앞 0.65~0.70 m, 또는 0.675 m 에서 좌우 ±0.10 m)에서 접는 자세부터 흡입하고 다시 접는다."""
    model, home, seeds = arm
    options, _ = _options()
    plan = plan_suction(model, spill_xy, floor_z, home, home, seeds, options)
    assert plan.success, plan.reason
    touch = model.fk(plan.descend[-1])
    assert touch[:3, 3] == pytest.approx([spill_xy[0], spill_xy[1],
                                          floor_z + options.tip_clearance_m], abs=3e-3)
    assert touch[2, 2] == pytest.approx(-1.0, abs=1e-2)     # 그리퍼가 수직 아래를 본다
    assert np.allclose(plan.to_home[-1], home)
    check = PlanOptions(body_margin_m=options.body_margin_m, floor_margin_m=options.floor_margin_m)
    assert not any(arm_collides(model, q, floor_z, check) for q in plan.descend + plan.ascend)


def test_far_spill_is_refused_with_reason(arm):
    """팔이 닿지 않는 거리면 경로 없이 이유를 돌려준다."""
    model, home, seeds = arm
    plan = plan_suction(model, (1.0, 0.0), -0.026, home, home, seeds, _options()[0])
    assert not plan.success
    assert '경로 없음' in plan.reason


def test_team_margin_is_too_strict_for_suction(arm):
    """상판 여유 6 cm 그대로면 풀리지 않는다 (흡입 구간만 여유를 줄인 이유)."""
    model, home, seeds = arm
    options = SuctionOptions(body_margin_m=0.06, tip_clearance_m=0.04)
    assert not plan_suction(model, (0.675, 0.0), -0.026, home, home, seeds, options).success


def test_spill_in_base_uses_robot_pose():
    """오염 map 좌표를 base_link 좌표로 바꾼다."""
    base = make_pose([2.0, 1.0, 0.0])
    base[:3, :3] = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]   # 왼쪽(+y)을 본다
    assert spill_in_base((2.0, 1.675), base) == pytest.approx((0.675, 0.0))


def test_tcp_height_helper(arm):
    """TCP 높이 함수는 fk 의 z 와 같다."""
    model, home, _ = arm
    assert tcp_height_m(model, home) == pytest.approx(model.fk(home)[2, 3])
