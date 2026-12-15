"""실행 중인 Isaac 씬의 시설·IBC·지게차를 Task ROS 엔드포인트에 등록한다."""

import numpy as np

from solvent.task_manager.forklift_adapter import load_facility_slots

from .fill_scene_bridge import FillSceneBridge
from .forklift_handling import ForkliftHandling, HandlingLimits
from .ibc_placement_observer import IbcPlacementObserver, PlacementLimits
from .swing_pipe_motion import SWING_FILL_ROOTS
from .tank_scene_state import TankSceneState, initialize_empty_tank_volumes
from .task_ros_bridge import IsaacTaskEndpoint, SceneStationPort

COUPLERS = {station: f'{root}/Coupler' for station, root in SWING_FILL_ROOTS.items()}


def attach_task_scene(node, world, stage, driver, waypoint, route_for_step, *,
                      slots_path, run_id: str, placement_limits: PlacementLimits,
                      handling_limits: HandlingLimits, stop_linear_mps: float,
                      stop_angular_radps: float, empty_start: bool = False,
                      open_ibc_lids: bool = False):
    """경로와 장애물 관측이 구성된 지게차를 실행 중인 A/B 씬에 연결한다.

    route_for_step은 목표 슬롯의 정렬 기준점까지 가는 전륜축 경로를 반환한다.
    호출자는 기존 driver.set_obstacle에 장애물 관측을 연결한다. 관측이 없으면
    지게차 주행기의 초기 차단 상태를 유지한다.
    반환값은 IsaacTaskEndpoint와 물리 콜백 해제용 FillSceneBridge다.
    """
    from isaacsim.core.utils.types import ArticulationAction

    slots = load_facility_slots(slots_path)
    placement = IbcPlacementObserver.from_isaac(stage, slots, COUPLERS, placement_limits)
    if open_ibc_lids:
        open_ibc_lids_for_review(stage, placement.tank_paths.values())
    if empty_start:
        initialize_empty_tank_volumes(stage, placement.tank_paths)
    stations = SceneStationPort(run_id)
    scene = FillSceneBridge(world, stage, stations, pipe_bodies=COUPLERS,
                            tank_paths=tuple(placement.tank_paths.values()),
                            automate_pipe_motion=True, install_lever_valves=True,
                            show_fill_visual=True)

    def command_fork(index, height):
        driver.articulation.apply_action(ArticulationAction(
            joint_positions=np.array([height]), joint_indices=np.array([index])))

    def pipe_clear(site):
        observation = stations.states.get(site)
        return (observation is not None and 0 <= world.current_time - observation[0] <= 0.1
                and observation[1].pipe_connected is False
                and observation[1].supply_flowing is False
                and scene.pipe_at(site, 'folded'))

    try:
        forklift = ForkliftHandling(driver, placement, pipe_clear, route_for_step,
                                    lambda: world.current_time, waypoint, command_fork,
                                    handling_limits, stop_linear_mps=stop_linear_mps,
                                    stop_angular_radps=stop_angular_radps)

        def read_xy(path):
            pose = placement.body_matrix(path)
            return None if pose is None else tuple(pose[:2, 3])

        tanks = TankSceneState(scene, stage, placement.tank_paths, slots, read_xy,
                               read_loaded_tank=lambda: forklift.observe()['load_tank_id'],
                               position_tolerance_m=placement_limits.xy_m,
                               read_tank_at=placement.tank_at)
        endpoint = IsaacTaskEndpoint(
            node, world, scene, stations, forklift, placement, tanks,
            {path: tank_id for tank_id, path in placement.tank_paths.items()},
            frame_id=slots['A'].frame_id)
        endpoint.attach()
    except (AttributeError, KeyError, RuntimeError, TypeError, ValueError):
        scene.close()
        raise
    return endpoint, scene


def open_ibc_lids_for_review(stage, tank_paths) -> None:
    """검토용 IBC 캡 조립체를 세션에서만 비활성화한다."""
    from pxr import Usd

    lids = [stage.GetPrimAtPath(path + '/ibc_tank/FillLid') for path in tank_paths]
    if not lids or any(not lid for lid in lids):
        raise ValueError('검토할 모든 IBC의 주입구 캡이 씬에 있어야 합니다.')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for lid in lids:
            if not lid.SetActive(False):
                raise RuntimeError(f'세션에서 IBC 캡을 열지 못했습니다. {lid.GetPath()}')
