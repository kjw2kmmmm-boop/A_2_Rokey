"""Isaac 물리 콜백을 대역으로 실행해 중앙 관측 전달을 검증한다."""

from types import SimpleNamespace

from isaac_sim.scripts.fill_scene_bridge import FillSceneBridge
from isaac_sim.scripts.scene_pipe_observation import (
    PipeJointBinding,
    PipeObservation,
    ScenePipeReader,
)
import pytest
from solvent.task_manager.safety_supervisor import (
    ActionKind,
    LeakCause,
    LeakPhase,
    RobotObservation,
    SafetySupervisor,
)


class TestWorld:
    """콜백 등록과 시뮬레이션 시간만 구현한다."""

    __test__ = False
    current_time = 0.0

    def add_physics_callback(self, name, callback_fn):
        self.callback = callback_fn

    def remove_physics_callback(self, name):
        self.callback = None

    def tick(self):
        self.current_time += 0.25
        self.callback(0.25)


def make_joint(pipe, tank, *, enabled=True, break_force=float('inf')):
    """USD 관절의 타입, 속성, 연결 대상만 제공한다."""
    fields = {'physics:jointEnabled': enabled, 'physics:breakForce': break_force,
              'physics:breakTorque': float('inf')}
    bodies = {'physics:body0': pipe, 'physics:body1': tank}
    return SimpleNamespace(
        GetTypeName=lambda: 'PhysicsFixedJoint', IsActive=lambda: True,
        GetAttribute=lambda name: SimpleNamespace(Get=lambda: fields[name]),
        GetRelationship=lambda name: SimpleNamespace(GetTargets=lambda: [bodies[name]]),
    )


def test_joint_reader_distinguishes_unknown_disabled_and_connected() -> None:
    """미장착 또는 파단 가능 관절은 미확인, 명시적 해제만 해제로 보고한다."""
    pipe, tank, other = '/World/Pipe', '/World/IBC1', '/World/Fixture'
    joint_path = '/World/CouplerJoint'
    prims = {pipe: object(), tank + '/Body': object(), other: object()}
    reader = ScenePipeReader(SimpleNamespace(GetPrimAtPath=prims.get),
                             {'A': PipeJointBinding(joint_path, pipe)}, (tank,))
    assert reader('A') == PipeObservation(None)
    prims[joint_path] = make_joint(pipe, tank + '/Body', enabled=False)
    assert reader('A') == PipeObservation(False)
    prims[joint_path] = make_joint(pipe, tank + '/Body', break_force=10.0)
    assert reader('A') == PipeObservation(None)
    prims[joint_path] = make_joint(pipe, other)
    assert reader('A') == PipeObservation(None)
    prims[joint_path] = make_joint(tank + '/Body', pipe)
    assert reader('A') == PipeObservation(True, tank)


def test_scene_callback_delivers_cutoff_feedback_to_supervisor(monkeypatch) -> None:
    """씬 스텝에서 차단을 적용하고 양쪽 정지 후에만 롤백한다."""
    volumes = {'/World/TankA': 0.0, '/World/TankB': 0.0}
    valves = dict.fromkeys(('A', 'B'))
    world = TestWorld()
    supervisor = SafetySupervisor(
        'test-run', ('A', 'B'), ('forklift',), 'forklift', 0.0,
        observation_max_age_sec=2.0, cutoff_timeout_sec=1.0,
        cutoff_max_attempts=2, step_timeout_sec=5.0,
    )

    def attribute(value):
        return SimpleNamespace(Get=lambda: value)

    def prim_at(path):
        if path == '/World/IBC/Filling':
            return SimpleNamespace(GetChildren=lambda: [
                SimpleNamespace(GetAttribute=lambda name: attribute('A')),
                SimpleNamespace(GetAttribute=lambda name: attribute('B')),
            ])
        if path in volumes:
            return SimpleNamespace(GetAttribute=lambda name: attribute(volumes[path]))
        for key in ('A', 'B'):
            if path == f'/World/Joint{key}':
                return make_joint(f'/World/Pipe{key}', f'/World/Tank{key}')
            if path == f'/World/Pipe{key}':
                return object()
        return None

    bridge = FillSceneBridge(
        world, SimpleNamespace(GetPrimAtPath=prim_at), supervisor,
        pipe_joints={key: PipeJointBinding(f'/World/Joint{key}', f'/World/Pipe{key}')
                     for key in ('A', 'B')},
        tank_paths=tuple(volumes),
        read_valve_open=valves.get,
    )
    monkeypatch.setattr(bridge, '_write_volume', volumes.__setitem__)
    world.tick()
    supervisor.observe_robot('test-run', world.current_time,
                             RobotObservation('forklift', True, False))
    with pytest.raises(ValueError, match='밸브'):
        bridge.begin_fill('A')
    valves.update(A=True, B=True)
    bridge.begin_fill('A')
    bridge.begin_fill('B')
    world.tick()
    assert volumes == {'/World/TankA': 2.5, '/World/TankB': 2.5}

    actions = supervisor.detect_leak(world.current_time, 'leak-1', LeakCause.SUPPLY_LINE)
    bridge.apply_cutoffs(action for action in actions if action.target == 'A')
    world.tick()
    supervisor.observe_robot('test-run', world.current_time,
                             RobotObservation('forklift', True, False))
    assert supervisor.tick(world.current_time) == ()
    assert supervisor.leak_phase is LeakPhase.ISOLATING
    assert volumes == {'/World/TankA': 2.5, '/World/TankB': 5.0}

    bridge.apply_cutoffs(action for action in actions if action.target == 'B')
    world.tick()
    actions = supervisor.tick(world.current_time)
    assert any(action.kind is ActionKind.ROLLBACK_PIPE for action in actions)
    assert volumes == {'/World/TankA': 2.5, '/World/TankB': 5.0}

    events = []
    monkeypatch.setattr(bridge, '_couplers', SimpleNamespace(
        disconnect=lambda target: events.append(('disconnect', target)),
    ))
    monkeypatch.setattr(bridge, '_pipe_motion', SimpleNamespace(
        request=lambda target, kind, now: events.append((kind, target)),
    ))
    bridge.apply_facility_actions(actions)
    target = next(action.target for action in actions if action.kind is ActionKind.ROLLBACK_PIPE)
    assert events == [('disconnect', target), ('rollback', target)]
    bridge.close()
    assert world.callback is None
