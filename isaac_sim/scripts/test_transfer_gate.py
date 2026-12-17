"""Isaac 없이 이송 관측 실패와 강체 선택을 검사한다."""

from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import MagicMock

from isaac_sim.scripts.transfer_gate import TransferProof, check_area, rigid_path


class TransferTest(TestCase):
    """접수와 이동 중 공통 판정."""

    def setUp(self):
        self.seq = SimpleNamespace(completed=0, index=4, tank_id='N_1',
                                   source='N_1', target='A', active=True)
        self.scene = SimpleNamespace(folded=lambda site: True)
        self.key = ('run', 0, 4, 'N_1', 'N_1', 'A')
        self.proof = TransferProof(self.key, 9.9, True, True)

    def reason(self, **changes):
        return check_area(self.scene, self.seq, lambda: True, 'run',
                          lambda key: replace(self.proof, **changes), lambda: 10., .5)

    def test_folded_missing(self):
        self.assertTrue(check_area(self.scene, self.seq, lambda: True, 'run'))
        self.scene.area_separated = lambda *_: None
        self.assertTrue(check_area(self.scene, self.seq, lambda: True))

    def test_parallel(self):
        self.scene.folded = lambda site: site == 'A'
        self.assertEqual(self.reason(), '')
        self.assertTrue(self.reason(reserved=False))
        self.assertTrue(self.reason(separated=False))

    def test_target(self):
        self.scene.folded = lambda site: site == 'B'
        self.assertTrue(self.reason())

    def test_expiry(self):
        self.assertEqual(self.reason(), '')
        for stamp in (9., 11., float('nan'), None):
            self.assertTrue(self.reason(stamp=stamp))

    def test_key(self):
        self.seq.index += 1
        self.assertTrue(self.reason())

    def test_error(self):
        self.assertTrue(check_area(self.scene, self.seq, lambda: True, 'run',
                                   lambda key: 1 / 0, lambda: 10., .5))

    def test_removal(self):
        self.seq.source, self.seq.target = 'A', 'N_1'
        self.proof = TransferProof(self.key[:4] + ('A', 'N_1'), 9.9, True, True,
                                   True, True, 9.7, True, 9.9, True, True)
        self.assertEqual(self.reason(), '')
        for field in ('stopped', 'lock_success', 'closed', 'disconnected', 'master_clear'):
            self.assertTrue(self.reason(**{field: False}))
        for stamp in (9.7, 9., 11., None):
            self.assertTrue(self.reason(closed_stamp=stamp))

    def test_body(self):
        stage, api = MagicMock(), MagicMock()
        api.return_value.GetRigidBodyEnabledAttr.return_value.Get.return_value = True
        body = MagicMock()
        stage.GetPrimAtPath.side_effect = lambda p: body if p.endswith('/Base') else None
        self.assertEqual(rigid_path(stage, '/root', api), '/root/Base')
        stage.GetPrimAtPath.side_effect = lambda p: body
        with self.assertRaises(ValueError):
            rigid_path(stage, '/root', api)
        api.return_value.GetRigidBodyEnabledAttr.return_value.Get.return_value = False
        with self.assertRaises(ValueError):
            rigid_path(stage, '/root', api)
