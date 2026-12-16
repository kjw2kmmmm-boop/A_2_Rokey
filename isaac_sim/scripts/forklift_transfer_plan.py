"""Step order for consecutive forklift transfers (pure Python, no Isaac).

One transfer moves one IBC from a source slot to a target slot in eight Task Manager
steps: four at the source (pickup) and four at the target (drop-off). The source and
target come from the commands themselves, so the same driver handles storage → station
(N_1 → A) and the return trip (A → N_1), one transfer after another.
"""
from dataclasses import dataclass
from math import hypot
from typing import Optional

PICKUP_ACTIONS = ('drive', 'align_pickup', 'insert_forks', 'lift')
DROPOFF_ACTIONS = ('drive', 'align_dropoff', 'lower', 'withdraw_forks')
ACTIONS = PICKUP_ACTIONS + DROPOFF_ACTIONS
# While these steps run, the IBC must stay on the forks (drive to target, align).
CARRYING_STEPS = (4, 5)

# Same values as forklift_cycle: main aisle centre line and the shortest straight
# reverse _retreat accepts (m).
AISLE_CENTER_Y_M = 3.5
RETREAT_MIN_DISTANCE_M = 0.8

# Active-station work area radius (m) around the station slot. Scene value that
# covers the swing-pipe zone and docking approach, and stays below the 2.5 m
# aisle-to-station distance so the shared aisle is never inside it. This is
# mock-side geometry only: a real scene still needs an explicit, fresh
# path-separation observation before a parallel transfer is allowed.
WORK_AREA_RADIUS_M = 1.2


def lane_segments(slots, source, destination):
    """
    Return the confirmed part of the transfer lane as ((start, end), label).

    The source leg is confirmed once the pickup slot is fixed; the shared-aisle
    run and the destination leg are confirmed only after the target step has
    fixed the destination. Unconfirmed parts of the plan are not verified.
    """
    segments = []
    if source:
        slot = slots[source]
        segments.append((
            ((slot.x_m, slot.y_m), (slot.x_m, AISLE_CENTER_Y_M)),
            f'출발 차로 {source}'))
    if destination:
        slot = slots[destination]
        leave = (slot.x_m, AISLE_CENTER_Y_M)
        if source:
            source_slot = slots[source]
            segments.append((
                ((source_slot.x_m, AISLE_CENTER_Y_M), leave),
                f'공용 통로 {source}→{destination}'))
        segments.append((
            (leave, (slot.x_m, slot.y_m)), f'도착 차로 {destination}'))
    return tuple(segments)


def point_segment_distance(point, start, end) -> float:
    """Return the distance (m) from a 2-D point to the segment start→end."""
    start_x, start_y = start
    end_x, end_y = end
    dx, dy = end_x - start_x, end_y - start_y
    length_sq = dx * dx + dy * dy
    if length_sq == 0.:
        return hypot(point[0] - start_x, point[1] - start_y)
    ratio = max(0., min(1., (
        (point[0] - start_x) * dx + (point[1] - start_y) * dy) / length_sq))
    return hypot(point[0] - (start_x + ratio * dx),
                 point[1] - (start_y + ratio * dy))


def lane_separated(slots, source, destination, active_sites,
                   radius_m=WORK_AREA_RADIUS_M):
    """Mock-side lane geometry: keep the confirmed lane from active areas.

    Uses the minimum distance from each active station slot to every confirmed
    lane segment. Returns (True, '') when all segments keep `radius_m` away,
    otherwise (False, reason naming the closest violation). A real scene must
    not use this as an observation: it only turns mock inputs into the
    explicit separation verdict that work_area_reason requires.
    """
    for site in active_sites:
        slot = slots[site]
        center = (slot.x_m, slot.y_m)
        for (start, end), label in lane_segments(slots, source, destination):
            gap_m = point_segment_distance(center, start, end)
            if gap_m < radius_m:
                return False, (f'[station={site}] 작업 영역과 {label} '
                               f'최소 거리 {gap_m:.2f} m < {radius_m:.1f} m')
    return True, ''


def transfer_steps(source: str, target: str) -> tuple:
    """Return the eight (action, site) steps that move one IBC from source to target."""
    if not source or not target or source == target:
        raise ValueError('출발 칸과 도착 칸은 서로 다른 이름이어야 합니다.')
    return tuple((action, source) for action in PICKUP_ACTIONS) + tuple(
        (action, target) for action in DROPOFF_ACTIONS)


def lane_direction_y(slot_y_m: float, aisle_y_m: float = AISLE_CENTER_Y_M) -> float:
    """Return +1 for a slot north of the main aisle and -1 for one south of it."""
    if abs(slot_y_m - aisle_y_m) < 0.5:
        raise ValueError(f'칸 y={slot_y_m:.2f} m가 주 통로 위에 있어 진입 방향을 정할 수 없습니다.')
    return 1.0 if slot_y_m > aisle_y_m else -1.0


def needs_retreat(axle_y_m: float, aisle_y_m: float = AISLE_CENTER_Y_M,
                  min_distance_m: float = RETREAT_MIN_DISTANCE_M) -> bool:
    """Return True when the front axle is inside a slot lane and must back out to the aisle.

    At the start pose the axle sits only ~0.65 m off the centre line, which is shorter
    than _retreat accepts, so that case drives on without reversing.
    """
    return abs(axle_y_m - aisle_y_m) >= min_distance_m


@dataclass
class TransferSequence:
    """Track which step of which transfer is next and reject anything out of order."""

    tank_id: Optional[str] = None
    source: Optional[str] = None
    target: Optional[str] = None
    index: int = 0
    completed: int = 0

    @property
    def active(self) -> bool:
        """Return True while a transfer has started and not finished."""
        return self.tank_id is not None

    def carrying(self) -> bool:
        """Return True while the IBC should be on the forks between the two slots."""
        return self.active and self.index in CARRYING_STEPS

    def expected(self) -> Optional[tuple]:
        """Return the (action, site) expected next, or None when the site is still open."""
        if not self.active:
            return None
        if self.index == len(PICKUP_ACTIONS) and self.target is None:
            return None
        return transfer_steps(self.source, self.target or '?')[self.index]

    def check(self, action: str, site: str, tank_id: str) -> int:
        """Validate the next command and return its step index (0-7).

        The first drive of a transfer fixes the IBC and the source; the drive after the
        lift fixes the target. A failed step halts the driver, so state set here is
        never reused after a failure.
        """
        if not tank_id or not site:
            raise ValueError('IBC 이름과 칸 이름이 필요합니다.')
        if not self.active:
            if action != 'drive':
                raise ValueError(f'새 이송은 drive로 시작해야 합니다. 받은 단계: {action}:{site}')
            self.tank_id, self.source, self.target, self.index = tank_id, site, None, 0
            return 0
        if tank_id != self.tank_id:
            raise ValueError(f'{self.tank_id} 이송 중에 {tank_id} 단계를 받았습니다.')
        if self.index == len(PICKUP_ACTIONS) and self.target is None:
            if action != 'drive' or site == self.source:
                raise ValueError(f'인양 뒤에는 다른 칸으로 가는 drive가 와야 합니다. 받은 단계: '
                                 f'{action}:{site}')
            self.target = site
            return self.index
        expected = self.expected()
        if (action, site) != expected:
            raise ValueError(f'{self.tank_id} 이송 순서가 맞지 않습니다. 기대: '
                             f'{expected[0]}:{expected[1]}, 받음: {action}:{site}')
        return self.index

    def advance(self) -> None:
        """Mark the checked step as done; after the last step the next transfer may start."""
        if not self.active:
            raise RuntimeError('진행 중인 이송이 없습니다.')
        self.index += 1
        if self.index == len(ACTIONS):
            self.tank_id = self.source = self.target = None
            self.index = 0
            self.completed += 1

    def label(self, running: bool) -> str:
        """Return the step name for logs: '<action>:<site>' or 'idle:<next>'."""
        if not self.active:
            name = 'done' if self.completed else 'drive:?'
        else:
            expected = self.expected()
            name = '{}:{}'.format(*expected) if expected else 'drive:?'
        return name if running else f'idle:{name}'
