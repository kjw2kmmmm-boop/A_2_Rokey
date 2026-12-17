"""5단계 순서와 예약 조합만 검사한다. 실제 이동·안착·속도 검증은 제외한다."""

from pathlib import Path
import unittest

import yaml

from isaac_sim.scripts.forklift_transfer_plan import (
    AISLE_CENTER_Y_M, TransferSequence, transfer_steps,
)
from solvent.task_manager.reservations import ReservationBook, Resource, ResourceKind
from solvent.task_manager.zone_gate import (
    Box, Occupancy, Request, Sample, claim_next, occupancy,
)


class TestHandoff(unittest.TestCase):
    """A와 B가 공유하는 통로에서 대기 및 재배정 조건을 확인한다."""

    def test_short_demo(self):
        root = Path(__file__).resolve().parents[2]
        path = root / 'src/solvent/config/facility_slots_team_trial.yaml'
        slots = {v['name']: v for v in yaml.safe_load(path.read_text())['slots']}
        self.assertEqual(len(slots), 10)
        x = slots['A']['x_m']
        self.assertEqual(x, slots['B']['x_m'])
        # 시험에서만 map과 USD를 동일하게 두며 치수와 시각은 합성 입력이다.
        turn = Box(x, AISLE_CENTER_Y_M, 2, 2)
        area = Box(x, slots['A']['y_m'], 2, 2)
        key = 'run/master/A/1'
        master = Sample(key, 4, 'map', (Box(x, AISLE_CENTER_Y_M, 1, 1),), True)

        def clear(zone, obs):
            return occupancy(zone, obs, expected_key=key, now=4.1,
                             age_sec=0.2, gap_m=0.1) is Occupancy.CLEAR

        book = ReservationBook()
        seq = TransferSequence()
        for tank, source, dest in [('N_1', 'N_1', 'A'), ('N_2', 'N_2', 'B'),
                                   ('N_1', 'A', 'N_1'), ('N_3', 'N_3', 'A')]:
            for i, (action, site) in enumerate(transfer_steps(source, dest)):
                if tank == 'N_2' and i == 4:
                    self.assertTrue(clear(area, master))
                    for obs, expected in [
                        (master, ()),
                        (Sample(key, 4, 'map', (Box(x, 6, 1, 1),), True), ('lift',)),
                    ]:
                        # 양쪽 배관이 접혀 있어도 공유 회전부는 독립 검사한다.
                        req = Request('lift', ('turn',), clear(turn, obs))
                        self.assertEqual(claim_next(book, master=None, lift=req,
                                                   normal_enabled=True), expected)
                self.assertEqual(seq.check(action, site, tank), i)
                seq.advance()
            if tank == 'N_2':
                # 모의 이탈 확인을 가정한 예약 반환
                book.release('lift', [Resource(ResourceKind.ZONE, 'turn')])
        self.assertEqual(seq.completed, 4)
        self.assertFalse(book.snapshot())
