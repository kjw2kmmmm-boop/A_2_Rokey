"""배치, 커플러 안착 및 지게차 단계의 물리 관측 조건을 시험한다."""

from types import SimpleNamespace

import numpy as np
import pytest

from isaac_sim.scripts.forklift_handling import ForkliftHandling, HandlingLimits
from isaac_sim.scripts.ibc_placement_observer import IbcPlacementObserver, PlacementLimits


def _pose(x, y, z):
    matrix = np.eye(4)
    matrix[:3, 3] = (x, y, z)
    return matrix


@pytest.fixture
def placement():
    slots = {name: SimpleNamespace(x_m=x, y_m=6, yaw_rad=0, frame_id='usd')
             for name, x in [('N_1', 3), ('A', 10.9)]}
    poses = {'/tank': _pose(3, 6, 0), '/pipe': _pose(10.9, 6, 1.14)}
    cap = [False]
    observer = IbcPlacementObserver(
        slots, {'N_1': '/tank'}, {'N_1': 0, 'A': 0}, {'A': '/pipe'},
        {'/tank': (_pose(0, 0, 1.072), 0.03, 0.025)},
        {'A': (np.eye(4), np.array([[.022, 0, -.022, 0], [0, .022, 0, -.022],
                                   [0, 0, 0, 0], [1, 1, 1, 1]]))},
        poses.get, PlacementLimits(.12, .025, .2, .002, .008, .08),
        lambda path: not cap[0])
    return observer, poses, cap


def test_seating_requires_landed_tank_open_neck_and_all_four_markers(placement):
    observer, poses, cap = placement
    assert observer('A', 'N_1') is None
    poses['/tank'] = _pose(10.9, 6, .09)
    assert observer('A', 'N_1') is None
    poses['/tank'] = _pose(10.9, 6, 0)
    assert observer('A', 'N_1').mating_point_path is None
    poses['/pipe'] = _pose(10.9, 6, 1.102)
    cap[0] = True
    assert observer('A', 'N_1').mating_point_path is None
    cap[0] = False
    observed = observer('A', 'N_1')
    assert observed.mating_point_path == '/pipe/MatingPoint'
    assert observed.world_frames[2][0, 3] == 10.9
    poses['/pipe'][0, 3] += .004
    assert observer('A', 'N_1').mating_point_path is None


class _Rig:
    def __init__(self, placement):
        self.observer, self.poses, _ = placement
        self.height = -.08
        self.time = 0.
        self.axle = np.array([3., 4.5])
        self.clear = True
        self.callback = None
        self.results = []
        self.target = self.height
        self.articulation = SimpleNamespace(
            get_dof_index=lambda name: 0, get_joint_positions=lambda: [self.height],
            get_joint_velocities=lambda: [0.])
        self.body = SimpleNamespace(
            get_world_pose=lambda: ([self.axle[0], self.axle[1] - .65, 0],
                                   [.5**.5, 0, 0, -.5**.5]),
            get_linear_velocity=lambda: [0, 0, 0], get_angular_velocity=lambda: [0, 0, 0])
        limits = HandlingLimits(1.5, .74, .65, -.08, .12, .08, .2, .025, .035,
                                .14, 10., .2)
        self.handler = ForkliftHandling(
            self, self.observer, lambda site: self.clear,
            lambda cmd: ((cmd['x_m'], 4.5, False),), lambda: self.time,
            lambda x, y, reverse=False: (x, y, reverse), self._fork, limits,
            stop_linear_mps=.02, stop_angular_radps=.04)

    def _fork(self, index, height):
        self.target = height

    def follow(self, route, callback):
        self.callback = callback
        self.route = route

    def stop(self):
        self.callback = None

    def start(self, action, site='N_1'):
        self.handler.execute(
            dict(action=action, target=site, frame_id='usd',
                 x_m=self.observer.slots[site].x_m, y_m=6),
            lambda ok, detail: self.results.append(ok))

    def settle(self):
        self.handler.step()
        self.time += .25
        self.handler.step()

    def finish_route(self):
        self.axle = np.asarray(self.route[-1][:2])
        self.callback('ok')
        self.callback = None

    def begin_pickup(self):
        for action in ('drive', 'align_pickup', 'insert_forks'):
            self.start(action)
            if self.callback is not None:
                self.finish_route()
            self.settle()
        self.start('lift')
        self.height = self.target


def test_full_placement_and_forklift_roundtrip_to_station(placement):
    rig = _Rig(placement)
    rig.begin_pickup()
    rig.poses['/tank'][2, 3] = .12
    rig.settle()
    assert rig.handler.observe()['load_tank_id'] == 'N_1'
    rig.start('drive', 'A')
    assert rig.route[0][2] is True
    rig.finish_route()
    rig.poses['/tank'] = _pose(10.9, 5.24, .12)
    rig.settle()
    rig.start('align_dropoff', 'A')
    rig.finish_route()
    rig.poses['/tank'][1, 3] = 6.
    rig.settle()
    rig.start('lower', 'A')
    rig.height = rig.target
    rig.settle()
    assert len(rig.results) == 6
    rig.poses['/tank'][2, 3] = 0.
    rig.settle()
    rig.start('withdraw_forks', 'A')
    rig.finish_route()
    rig.settle()
    assert rig.results == [True] * 8
    assert not rig.handler.observe()['load_tank_id']
    assert rig.observer.tank_at('A') == 'N_1'


def test_fork_height_alone_does_not_confirm_pickup(placement):
    rig = _Rig(placement)
    rig.begin_pickup()
    rig.settle()
    assert rig.results == [True] * 3
    rig.time += 11
    rig.handler.step()
    assert rig.results[-1] is False


def test_pipe_clearance_and_load_slip_are_checked(placement):
    rig = _Rig(placement)
    rig.begin_pickup()
    rig.poses['/tank'][2, 3] = .12
    rig.settle()
    rig.start('drive', 'A')
    rig.poses['/tank'][1, 3] -= .3
    rig.handler.step()
    assert rig.results[-1] is False
    rig = _Rig(placement)
    rig.clear = False
    with pytest.raises(ValueError, match='연결 해제'):
        rig.start('drive', 'A')


def test_withdraw_rejects_pallet_that_moves_with_forks(placement):
    rig = _Rig(placement)
    rig.begin_pickup()
    rig.poses['/tank'][2, 3] = .12
    rig.settle()
    rig.start('drive', 'A')
    rig.finish_route()
    rig.poses['/tank'] = _pose(10.9, 5.24, .12)
    rig.settle()
    rig.start('align_dropoff', 'A')
    rig.finish_route()
    rig.poses['/tank'][1, 3] = 6.
    rig.settle()
    rig.start('lower', 'A')
    rig.height = rig.target
    rig.poses['/tank'][2, 3] = 0.
    rig.settle()
    rig.start('withdraw_forks', 'A')
    rig.poses['/tank'][1, 3] -= .04
    rig.handler.step()
    assert rig.results == [True] * 7 + [False]


def test_open_cap_cannot_pass_when_neck_is_wider_than_sleeve(placement):
    observer, poses, _ = placement
    poses['/tank'] = _pose(10.9, 6, 0)
    poses['/pipe'] = _pose(10.9, 6, 1.102)
    observer._sleeve_radius_m = {'A': .023}
    assert observer('A', 'N_1').coupling_blocked
    assert observer('A', 'N_1').mating_point_path is None


def test_review_lid_is_opened_only_in_session_layer():
    pytest.importorskip('pxr')
    from pxr import Usd
    from isaac_sim.scripts.task_scene_binding import open_ibc_lids_for_review

    stage = Usd.Stage.CreateInMemory()
    lid = '/IBC/ibc_tank/FillLid'
    stage.DefinePrim(lid + '/Cap')
    before = stage.GetRootLayer().ExportToString()
    open_ibc_lids_for_review(stage, ['/IBC'])
    assert not stage.GetPrimAtPath(lid).IsActive()
    assert not stage.GetPrimAtPath(lid + '/Cap')
    assert stage.GetRootLayer().ExportToString() == before


def test_review_separates_expected_seat_contact_from_interference():
    from isaac_sim.scripts.verify_coupler_seating import _classify_contact

    pipe = '/World/SwingFill/North/Coupler'
    seat = pipe + '/CollisionShapes/Seat_00'
    neck = '/World/IBC/Tank/ibc_tank/TopValve/OutletNeck'
    assert _classify_contact((seat, neck), pipe, neck, 'final_seat', -.0005) == 'seat_contact'
    assert _classify_contact((neck, seat), pipe, neck, 'final_seat', -.002) == 'interference'
    assert _classify_contact((seat, neck), pipe, neck, 'descent', -.0005) == 'interference'
    assert _classify_contact((seat, '/World/Walls/North'), pipe, neck, 'rotation',
                             -.0005) == 'interference'
    assert _classify_contact((seat, '/World/Walls/North'), pipe, neck, 'rotation',
                             .0005) == 'proximity'


def test_fill_stream_starts_at_inlet_and_remains_above_liquid():
    from isaac_sim.scripts.ibc_fill_visual import stream_positions

    inlet = (.001, -.001, 1.267)
    low = stream_positions(1., inlet, .17, .0035)
    high = stream_positions(1., inlet, .97, .0035)
    assert len(low) > len(high) > 0
    assert max(point[2] for point in low) == pytest.approx(inlet[2])
    assert min(point[2] for point in low) > .17 + .0035
    assert min(point[2] for point in high) > .97 + .0035
    assert stream_positions(0., inlet, .17, .0035) == []
