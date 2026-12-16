"""Isaac Sim 5.1에서 A/B 커플러 전개·안착·간섭을 검증한다.

Script Editor에서 verify_ab()를 asyncio 작업으로 실행한다. 검토용 익명
USD 스테이지를 사용하며, 결과 JSON에는 단계와 충돌 프림 경로가 남는다.
"""

import asyncio
import json
from pathlib import Path
from tempfile import gettempdir
from time import monotonic

import numpy as np

from solvent.task_manager.forklift_adapter import load_facility_slots

from .ibc_placement_observer import IBC_COUPLING_NECK, IbcPlacementObserver, PlacementLimits
from .runtime_couplers import RuntimeCouplers
from .scene_pipe_observation import ScenePipeReader
from .swing_pipe_motion import ROTATION_DURATION_SEC, SwingPipeMotion
from .task_scene_binding import COUPLERS

_ROOT = Path(__file__).resolve().parents[2]
_TANKS = {'A': 'N_1', 'B': 'S_1'}
_LIMITS = PlacementLimits(.015, .015, .035, .002, .003, .035)
_SEAT_DISTANCE_M = .001
_MAX_PENETRATION_M = .001


def _within(path: str, root: str) -> bool:
    return path == root or path.startswith(root + '/')


def _classify_contact(pair: tuple[str, str], coupler: str, neck: str,
                      stage_phase: str, separation_m: float) -> str | None:
    assembly = coupler.rsplit('/', 1)[0]
    moving = (coupler, assembly + '/Swing')
    if not any(_within(path, body) for path in pair for body in moving):
        return None
    if all(_within(path, assembly) for path in pair):
        return 'assembly_internal'
    seat = any(path.startswith(coupler + '/CollisionShapes/Seat_') for path in pair)
    if seat and neck in pair and stage_phase == 'final_seat':
        if -_MAX_PENETRATION_M <= separation_m <= _SEAT_DISTANCE_M:
            return 'seat_contact'
    return 'interference' if separation_m < 0 else 'proximity'


def _prepare(stage, slots) -> None:
    from pxr import Gf, PhysxSchema, Usd

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        physics = PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath('/World/Physics'))
        physics.CreateReportKinematicStaticPairsAttr().Set(True)
        physics.CreateReportKinematicKinematicPairsAttr().Set(True)
        for station, tank_id in _TANKS.items():
            slot = slots[station]
            tank = stage.GetPrimAtPath(slots[tank_id].usd_prim_path)
            if not tank.GetAttribute('xformOp:translate').Set(Gf.Vec3d(slot.x_m, slot.y_m, 0)):
                raise RuntimeError(f'{station} 작업장에 검토용 IBC를 배치하지 못했습니다.')
            for path in (str(tank.GetPath()), COUPLERS[station],
                         COUPLERS[station].rsplit('/', 1)[0] + '/Swing'):
                api = PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(path))
                if not api.CreateThresholdAttr().Set(0.0):
                    raise RuntimeError(f'PhysX 접촉 보고를 켜지 못했습니다. {path}')


async def _update_until(app, condition, timeout_sec: float = 45.0) -> None:
    deadline = monotonic() + timeout_sec
    while not condition():
        if monotonic() >= deadline:
            raise RuntimeError('Isaac 물리 스텝 대기 시간이 초과됐습니다.')
        await app.next_update_async()


async def _run_stations(stage, app, timeline, slots) -> dict:
    from omni.physx import get_physx_interface, get_physx_simulation_interface
    from pxr import PhysicsSchemaTools

    _prepare(stage, slots)
    motion = SwingPipeMotion(stage)
    elapsed = 0.0
    step_count = 0
    recording = None

    def tick(dt_sec):
        nonlocal elapsed, step_count
        elapsed += dt_sec
        step_count += 1

    def contacts(headers, data):
        if recording is None:
            return
        phase, station, neck, records = recording
        for header in headers:
            index, count = header.contact_data_offset, header.num_contact_data
            if not count:
                continue
            pair = tuple(sorted(str(PhysicsSchemaTools.intToSdfPath(encoded))
                                for encoded in (header.collider0, header.collider1)))
            separation = min(float(data[i].separation) for i in range(index, index + count))
            kind = _classify_contact(pair, COUPLERS[station], neck, phase, separation)
            if kind is not None:
                key = (phase, kind, *pair)
                previous = records.get(key)
                if previous is None or separation < previous['separation_m']:
                    records[key] = {'phase': phase, 'kind': kind, 'colliders': pair,
                                    'separation_m': separation, 'simulation_sec': elapsed}

    step_sub = get_physx_interface().subscribe_physics_step_events(tick)
    contact_sub = get_physx_simulation_interface().subscribe_contact_report_events(contacts)

    async def frames(count=3):
        target = step_count + count
        await _update_until(app, lambda: step_count >= target)

    try:
        timeline.play()
        await frames(24)
        placement = IbcPlacementObserver.from_isaac(stage, slots, COUPLERS, _LIMITS)
        couplers = RuntimeCouplers(stage, COUPLERS, tank_paths=tuple(placement.tank_paths.values()))
        reader = ScenePipeReader(stage, couplers.bindings, couplers.tank_paths)
        results = {}
        for station, tank_id in _TANKS.items():
            tank = placement.tank_paths[tank_id]
            neck = tank + IBC_COUPLING_NECK
            records = {}
            began = elapsed
            motion.request(station, 'deploy', began)
            deadline = monotonic() + 90.0
            while not motion.is_at(station, 'deployed'):
                if monotonic() >= deadline:
                    raise RuntimeError(f'{station} 배관 전개 시간이 초과됐습니다.')
                motion.step(elapsed)
                phase = 'rotation' if elapsed - began < ROTATION_DURATION_SEC else 'descent'
                if motion.is_at(station, 'deployed'):
                    phase = 'final_seat'
                recording = phase, station, neck, records
                await frames(1)
            await frames(12)
            seat = placement(station, tank_id)
            aligned = seat is not None and seat.mating_point_path is not None
            interference = any(event['kind'] == 'interference' for event in records.values())
            seat_contact = any(event['kind'] == 'seat_contact' for event in records.values())
            joint_verified = False
            reason = seat.coupling_blocked if seat is not None else 'IBC 배치 관측 실패'
            recording = None

            if aligned and not interference and seat_contact:
                couplers.connect(station, tank, seat.mating_point_path,
                                 seat_confirmed=True, world_frames=seat.world_frames)
                try:
                    await frames(12)
                    observation = reader(station)
                    after = placement(station, tank_id)
                    # numpy 비교 결과(np.bool_)는 결과 JSON에 저장되지 않으므로 bool로 바꾼다.
                    joint_verified = bool(
                        observation.connected is True and observation.tank_path == tank
                        and after is not None and after.mating_point_path is not None
                        and np.linalg.norm(after.world_frames[2][:3, 3] -
                                           seat.world_frames[2][:3, 3]) <= _LIMITS.seat_z_m)
                finally:
                    couplers.disconnect(station)
            if not aligned and not reason:
                reason = 'Ø50 목과 커플러 안착점의 물리 자세 불일치'
            elif interference:
                reason = '배관 이동 또는 안착 중 예상 외 관통 감지'
            elif not seat_contact:
                reason = '최종 안착면의 PhysX 접촉 보고 없음'
            elif not joint_verified:
                reason = '관절 생성 이후 연결·자세 유지 확인 실패'

            results[station] = {
                'status': 'PASS' if joint_verified else 'FAIL',
                'tank_id': tank_id, 'neck_prim': neck,
                'aligned': aligned, 'seat_contact': seat_contact,
                'interference': interference, 'joint_verified': joint_verified,
                'mating_height_m': float(seat.world_frames[0][2, 3]) if aligned else None,
                'reason': reason, 'contacts': list(records.values()),
            }
        return results
    finally:
        contact_sub = None
        step_sub = None
        timeline.stop()


async def verify_ab(report_path: str | Path | None = None) -> dict:
    """익명 검토 스테이지에서 A/B를 시험하고 결과를 JSON으로 남긴다."""
    import carb
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from pxr import Sdf, Usd, UsdGeom

    context = omni.usd.get_context()
    timeline = omni.timeline.get_timeline_interface()
    if timeline.is_playing():
        raise RuntimeError('현재 씬을 정지한 뒤 검증을 시작해 주세요.')
    previous = context.get_stage()
    app = omni.kit.app.get_app()
    source = _ROOT / 'isaac_sim/scenes/solvent_swing_fill_review.usda'
    root = Sdf.Layer.CreateAnonymous('ab-coupler-review.usda')
    root.subLayerPaths = [str(source)]
    stage = Usd.Stage.Open(root)
    stage.SetTimeCodesPerSecond(24)
    stage.SetFramesPerSecond(24)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(10000)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    slots = load_facility_slots(_ROOT / 'src/solvent/config/facility_slots.yaml')
    target = Path(report_path or Path(gettempdir()) / 'rokey-ab-coupler-verification.json')
    report = {'scene': str(source), 'status': 'ERROR', 'stations': {}}
    try:
        ok, error = await context.attach_stage_async(stage)
        if not ok:
            raise RuntimeError(error)
        report['stations'] = await _run_stations(stage, app, timeline, slots)
        report['status'] = ('PASS' if all(row['status'] == 'PASS'
                                         for row in report['stations'].values()) else 'FAIL')
    except (AttributeError, ImportError, KeyError, RuntimeError, TypeError, ValueError) as error:
        report['error'] = str(error)
        raise
    finally:
        try:
            if previous is not None and context.get_stage() == stage:
                restored, error = await context.attach_stage_async(previous)
                if not restored:
                    report['restore_error'] = error
        finally:
            target.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
            carb.log_warn(f'A/B 커플러 검증 {report["status"]}. 결과: {target}')
    return report
