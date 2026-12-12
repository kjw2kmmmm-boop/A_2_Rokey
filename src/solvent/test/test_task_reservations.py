"""ReservationBook의 all-or-nothing 예약 동작을 확인하는 단위 테스트."""
import threading
import unittest

from solvent.task_manager.reservations import (
    InvalidOwnerError,
    InvalidResourceError,
    ReservationBook,
    ReservationConflictError,
    Resource,
    ResourceKind,
)

IBC_1 = Resource(ResourceKind.IBC, 'ibc-1')
STATION_1 = Resource(ResourceKind.STATION, 'station-1')
ROBOT_1 = Resource(ResourceKind.ROBOT, 'robot-1')
ZONE_1 = Resource(ResourceKind.ZONE, 'zone-1')


class ReservationBookTest(unittest.TestCase):
    """예약, 해제, 스냅샷, 동시성 규칙을 검증한다."""

    def setUp(self) -> None:
        """각 테스트마다 빈 장부를 만든다."""
        self.book = ReservationBook()

    def test_claim_reserves_all_kinds(self) -> None:
        """서로 다른 종류의 자원을 한 번에 모두 예약한다."""
        newly = self.book.claim(
            'robot-a', [IBC_1, STATION_1, ROBOT_1, ZONE_1]
        )

        self.assertEqual(set(newly), {IBC_1, STATION_1, ROBOT_1, ZONE_1})
        self.assertEqual(
            dict(self.book.snapshot()),
            {
                IBC_1: 'robot-a',
                STATION_1: 'robot-a',
                ROBOT_1: 'robot-a',
                ZONE_1: 'robot-a',
            },
        )

    def test_claim_is_all_or_nothing_on_conflict(self) -> None:
        """다른 소유자와 충돌하면 새 자원도 하나도 예약하지 않는다."""
        self.book.claim('robot-a', [STATION_1])

        with self.assertRaises(ReservationConflictError) as raised:
            self.book.claim('robot-b', [IBC_1, ZONE_1, STATION_1])

        self.assertEqual(raised.exception.conflicts, (STATION_1,))
        self.assertEqual(dict(self.book.snapshot()), {STATION_1: 'robot-a'})

    def test_claim_is_idempotent_for_same_owner(self) -> None:
        """같은 소유자가 다시 예약해도 오류 없이 유지된다."""
        self.book.claim('robot-a', [IBC_1, ZONE_1])

        newly = self.book.claim('robot-a', [IBC_1, ZONE_1])

        self.assertEqual(newly, ())
        self.assertEqual(
            dict(self.book.snapshot()),
            {IBC_1: 'robot-a', ZONE_1: 'robot-a'},
        )

    def test_claim_deduplicates_repeated_resource(self) -> None:
        """한 요청 안의 중복 자원은 한 번만 예약한다."""
        newly = self.book.claim('robot-a', [IBC_1, IBC_1])

        self.assertEqual(newly, (IBC_1,))
        self.assertEqual(dict(self.book.snapshot()), {IBC_1: 'robot-a'})

    def test_empty_claim_rejected(self) -> None:
        """빈 예약 요청은 거부한다."""
        for request in ([], (), iter(())):
            with self.subTest(request=request):
                with self.assertRaises(InvalidResourceError):
                    self.book.claim('robot-a', request)
        self.assertEqual(dict(self.book.snapshot()), {})

    def test_invalid_owner_rejected(self) -> None:
        """문자열이 아니거나 비어 있는 소유자 ID는 거부한다."""
        for owner in ('', '   ', None, 123):
            with self.subTest(owner=owner):
                with self.assertRaises(InvalidOwnerError):
                    self.book.claim(owner, [IBC_1])
        self.assertEqual(dict(self.book.snapshot()), {})

    def test_release_is_owner_only(self) -> None:
        """다른 소유자는 남의 자원을 해제할 수 없다."""
        self.book.claim('robot-a', [IBC_1])

        with self.assertRaises(ReservationConflictError):
            self.book.release('robot-b', [IBC_1])

        self.assertEqual(dict(self.book.snapshot()), {IBC_1: 'robot-a'})
        self.assertEqual(self.book.release('robot-a', [IBC_1]), (IBC_1,))
        self.assertEqual(dict(self.book.snapshot()), {})

    def test_release_is_idempotent(self) -> None:
        """반복 해제와 미예약 자원 해제는 오류 없이 무시한다."""
        self.book.claim('robot-a', [IBC_1])

        self.assertEqual(self.book.release('robot-a', [IBC_1]), (IBC_1,))
        self.assertEqual(self.book.release('robot-a', [IBC_1]), ())
        self.assertEqual(self.book.release('robot-a', [ZONE_1]), ())
        self.assertEqual(dict(self.book.snapshot()), {})

    def test_release_is_all_or_nothing_on_foreign_resource(self) -> None:
        """다른 소유자 자원이 섞이면 해제 요청 전체를 거부한다."""
        self.book.claim('robot-a', [IBC_1])
        self.book.claim('robot-b', [STATION_1])

        with self.assertRaises(ReservationConflictError) as raised:
            self.book.release('robot-a', [IBC_1, STATION_1])

        self.assertEqual(raised.exception.conflicts, (STATION_1,))
        self.assertEqual(
            dict(self.book.snapshot()),
            {IBC_1: 'robot-a', STATION_1: 'robot-b'},
        )

    def test_snapshot_is_immutable_copy(self) -> None:
        """스냅샷은 읽기 전용이며 이후 변경의 영향을 받지 않는다."""
        self.book.claim('robot-a', [IBC_1])
        snapshot = self.book.snapshot()

        with self.assertRaises(TypeError):
            snapshot[ZONE_1] = 'robot-b'  # type: ignore[index]

        self.book.claim('robot-a', [ZONE_1])

        self.assertNotIn(ZONE_1, snapshot)
        self.assertEqual(snapshot[IBC_1], 'robot-a')
        self.assertEqual(self.book.snapshot()[ZONE_1], 'robot-a')

    def test_invalid_resources_rejected(self) -> None:
        """자원 형식이 잘못되면 거부한다."""
        with self.assertRaises(InvalidResourceError):
            Resource(ResourceKind.IBC, '')
        with self.assertRaises(InvalidResourceError):
            Resource('ibc', 'ibc-1')  # type: ignore[arg-type]
        with self.assertRaises(InvalidResourceError):
            self.book.claim('robot-a', ['ibc-1'])  # type: ignore[list-item]
        self.assertEqual(dict(self.book.snapshot()), {})

    def test_concurrent_claims_allow_single_owner(self) -> None:
        """동시에 같은 자원을 예약하면 한 소유자만 성공한다."""
        barrier = threading.Barrier(8)
        outcomes: list[str] = []

        def attempt(owner: str) -> None:
            barrier.wait()
            try:
                self.book.claim(owner, [IBC_1])
            except ReservationConflictError:
                outcomes.append('conflict')
            else:
                outcomes.append('claimed')

        threads = [
            threading.Thread(target=attempt, args=(f'robot-{index}',))
            for index in range(8)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()

        self.assertEqual(outcomes.count('claimed'), 1)
        self.assertEqual(outcomes.count('conflict'), 7)
        self.assertEqual(len(self.book.snapshot()), 1)


if __name__ == '__main__':
    unittest.main()
