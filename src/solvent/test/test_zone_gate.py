"""합성 치수로 검사한다. 시험 수치를 운용 설정으로 사용하지 않는다."""

from dataclasses import replace
from math import inf, nan, pi
import unittest

from solvent.task_manager.reservations import ReservationBook, Resource, ResourceKind
from solvent.task_manager.zone_gate import (
    Box, Occupancy, Request, Sample, claim_next, occupancy, separated,
)


class TestZoneGate(unittest.TestCase):
    """마스터와 적재 지게차의 실제 점유와 예약을 구분한다."""

    def setUp(self):
        self.zone = Box(10.4, 6, 2, 2)
        self.body = Box(10.4, 3.5, 1, 1)
        self.sample = Sample('demo/master/01/v2', 9.9, 'map', (self.body,), True)
        self.book = ReservationBook()
        self.master = Request('master:01', ('turn',), True)
        self.lift = Request('lift:02', ('turn',), True)

    def read(self, sample, zone=None, gap=0.1):
        return occupancy(zone or self.zone, sample, expected_key=self.sample.key,
                         now=10, age_sec=0.2, gap_m=gap)

    def test_clear_station_but_occupied_turn(self):
        self.assertIs(self.read(self.sample), Occupancy.CLEAR)
        turn = Box(10.4, 3.5, 2, 2)
        self.assertIs(self.read(self.sample, turn), Occupancy.OCCUPIED)

    def test_contact_and_gap(self):
        for x in (0, 1.9, 2, 2.1):
            self.assertFalse(separated(Box(0, 0, 2, 2), Box(x, 0, 2, 2), 0.1))
        self.assertTrue(separated(Box(0, 0, 2, 2), Box(2.11, 0, 2, 2), 0.1))

    def test_offset_and_rotation(self):
        tool = Box(10.4, 3.5, 2.8, 0.2, yaw=pi/2, dx=0.5)
        self.assertFalse(separated(self.zone, tool, 0.1))
        self.assertTrue(separated(self.zone, replace(tool, angle=pi/2), 0.1))

    def test_diagonal_separation(self):
        a = Box(0, 0, 4, 0.2, pi/4)
        b = replace(a, y=1)
        self.assertTrue(separated(a, b, 0.1))
        self.assertTrue(separated(b, a, 0.1))

    def test_extended_tool(self):
        tool = Box(10.4, 5, 0.2, 0.2)
        self.assertIs(self.read(replace(self.sample, parts=(self.body, tool))),
                      Occupancy.OCCUPIED)

    def test_unknown(self):
        for data in [None, *[replace(self.sample, **kw) for kw in (
            dict(stamp=9), dict(stamp=10.1), dict(stamp=nan), dict(parts=()),
            dict(complete=False), dict(key='demo/master/01/v1'), dict(frame='odom'),
        )]]:
            self.assertIs(self.read(data), Occupancy.UNKNOWN)
        self.assertIs(self.read(self.sample, gap=None), Occupancy.UNKNOWN)

    def test_invalid_size(self):
        for n in (0, -1, nan, inf):
            with self.assertRaises(ValueError):
                Box(0, 0, n, 1)

    def claim(self, master, lift, enabled=True):
        return claim_next(self.book, master=master, lift=lift, normal_enabled=enabled)

    def test_master_first(self):
        self.assertEqual(self.claim(self.master, self.lift), ('master:01',))

    def test_parallel(self):
        self.assertEqual(self.claim(self.master, replace(self.lift, zones=('N2',))),
                         ('master:01', 'lift:02'))

    def test_loaded_segment_and_handoff(self):
        current = Resource(ResourceKind.ZONE, 'turn')
        self.book.claim(self.lift.owner, [current])
        master = replace(self.master, zones=('turn', 'next'))
        lift = replace(self.lift, zones=('next',))
        self.assertEqual(self.claim(master, lift), ())
        self.assertEqual(dict(self.book.snapshot()), {current: self.lift.owner})
        self.book.release(self.lift.owner, [current])
        self.assertEqual(self.claim(master, lift), ('master:01',))

    def test_pause_and_replan(self):
        self.assertEqual(self.claim(None, self.lift, False), ())
        self.assertEqual(self.claim(replace(self.master, path_clear=False), self.lift), ())
        self.assertFalse(self.book.snapshot())
