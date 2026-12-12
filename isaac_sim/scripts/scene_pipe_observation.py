"""USD 커플러 관절을 읽어 연결 여부와 대상 IBC 프림을 확인한다."""

from collections.abc import Mapping
from dataclasses import dataclass


@dataclass(frozen=True)
class PipeObservation:
    """해당 물리 스텝에서 관측한 배관 상태와 대상 IBC의 USD 경로."""

    connected: bool | None
    tank_path: str | None = None


@dataclass(frozen=True)
class PipeJointBinding:
    """작업장의 런타임 커플러 관절과 배관 쪽 본체 USD 경로."""

    joint_path: str
    pipe_body_path: str


class ScenePipeReader:
    """작업장별로 명시된 비파단 고정 관절에서 현재 연결을 읽는다."""

    def __init__(self, stage, bindings: Mapping[str, PipeJointBinding],
                 tank_paths: tuple[str, ...]) -> None:
        self._stage = stage
        self._bindings = dict(bindings)
        self._tank_paths = tank_paths

    def __call__(self, station_id: str) -> PipeObservation:
        """유효한 관절과 유일한 IBC가 관측되면 연결로 보고한다."""
        binding = self._bindings.get(station_id)
        if binding is None:
            return PipeObservation(None)
        joint = self._stage.GetPrimAtPath(binding.joint_path)
        if not joint or joint.GetTypeName() != 'PhysicsFixedJoint' or not joint.IsActive():
            return PipeObservation(None)
        enabled = joint.GetAttribute('physics:jointEnabled').Get()
        if enabled is False:
            return PipeObservation(False)
        # USD enabled 값만으로는 PhysX에서 파단된 관절을 구분할 수 없다.
        if enabled is not True or any(
            joint.GetAttribute(f'physics:{limit}').Get() != float('inf')
            for limit in ('breakForce', 'breakTorque')
        ):
            return PipeObservation(None)

        bodies = [joint.GetRelationship(f'physics:body{index}').GetTargets()
                  for index in (0, 1)]
        if any(len(targets) != 1 for targets in bodies):
            return PipeObservation(None)
        first, second = (str(targets[0]) for targets in bodies)
        if first == second or binding.pipe_body_path not in (first, second):
            return PipeObservation(None)
        tank_body = second if first == binding.pipe_body_path else first
        if any(not self._stage.GetPrimAtPath(path) for path in (first, second)):
            return PipeObservation(None)
        matches = [path for path in self._tank_paths
                   if tank_body == path or tank_body.startswith(path + '/')]
        return PipeObservation(True, matches[0]) if len(matches) == 1 else PipeObservation(None)
