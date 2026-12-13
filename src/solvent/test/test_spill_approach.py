"""누출 앞 이동 계산, 로봇 상태 판단, 누출 시험 설정."""
import math

import pytest
from solvent.facility.leak_scenario_node import build_tanks
from solvent.nav.master_status_node import JointMotion
from solvent.nav.spill_approach_plan import (
    approach_radius, body_gap, disk_from_regions, smallest_gap,
)
from solvent.nav.spill_geometry import Disk

BODY = (0.466, 0.395)


def test_disk_wraps_all_regions():
    disk = disk_from_regions([(1.0, 2.0, 1.2, 2.2), (1.2, 2.0, 1.4, 2.2)])
    assert (disk.x, disk.y, disk.radius) == pytest.approx((1.2, 2.1, 0.2))


@pytest.mark.parametrize('boxes', [[], [(0.0, 0.0, 1.0)], [(0.0, 0.0, math.inf, 1.0)]])
def test_disk_rejects_bad_regions(boxes):
    with pytest.raises(ValueError):
        disk_from_regions(boxes)


def test_approach_distance_grows_only_for_big_spills():
    assert approach_radius(0.05, 0.95, 0.68, 0.10, 0.04) == pytest.approx(0.95)
    assert approach_radius(0.225, 0.95, 0.68, 0.10, 0.04) == pytest.approx(1.065)


def test_body_gap_front_side_and_overlap():
    assert body_gap((0.0, 0.0, 0.0), Disk(0.80, 0.0, 0.15), BODY) == pytest.approx(0.184)
    assert body_gap((0.0, 0.0, math.pi / 2), Disk(0.80, 0.0, 0.15), BODY) == pytest.approx(0.255)
    assert body_gap((0.0, 0.0, 0.0), Disk(0.40, 0.0, 0.10), BODY) < 0.0


def test_smallest_gap_sees_the_whole_motion():
    spill = (Disk(1.0, 0.0, 0.10),)
    passing = smallest_gap((0.0, 0.0, 0.0), (2.0, 0.0), spill, BODY)
    assert passing < 0.0                       # 끝에서는 멀어도 지나가는 동안 밟는다
    assert smallest_gap((0.0, 0.0, 0.0), (0.1, 0.0), spill, BODY) == pytest.approx(0.334, abs=1e-3)


def test_joint_motion_needs_window_and_detects_motion():
    motion = JointMotion(moving_rad_s=0.03, window_sec=0.3)
    motion.update(0.0, ['a', 'b'], [0.0, 0.0])
    assert motion.moving is None
    motion.update(0.1, ['a', 'b'], [0.5, 0.0])
    assert motion.moving is None               # 비교할 시간이 아직 안 됐다
    motion.update(0.4, ['a', 'b'], [0.5, 0.0])
    assert motion.moving is True
    motion.update(0.8, ['a', 'b'], [0.501, 0.0])
    assert motion.moving is False


def test_build_tanks_checks_lengths_and_numbers():
    assert build_tanks(['N_1'], ['북쪽 1번'], [3.1], [5.0])['N_1']['y'] == 5.0
    for bad in ((['A', 'A'], ['a', 'b'], [1, 2], [1, 2]), (['A'], ['a'], [1, 2], [1]),
                ([], [], [], []), (['A'], ['a'], [math.nan], [1])):
        with pytest.raises(ValueError):
            build_tanks(*bad)
