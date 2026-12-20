#!/usr/bin/env python3
"""지게차 리프트(lift_joint) 힘(maxForce)별 도달 높이 측정 프로브 (Isaac standalone, 작성만 — GPU PC에서 실행).

    <Isaac 폴더>/python.sh lift_force_probe.py --forces 5000,10000,20000 --repeats 2 --out results.jsonl

이 스크립트는 씬(forklift_navigation_review.usda, NVIDIA ForkliftB 원격 USD 참조)을 새로 열고,
파일은 저장하지 않는다. 리프트 게인(maxForce/stiffness)은 실행 중(런타임)에만 바꾸고 되돌린다.

지금까지의 코드(forklift_cycle.Cycle._lift_to 등)는 lift_joint에 joint_positions만 주고
게인을 설정하지 않는다. 게인 기본값은 원격 USD 에셋(ForkliftB/forklift_b.usd)의
관절 드라이브에 들어 있으며 로컬 저장소에는 값이 없다. 이 프로브는 시작 시 현재 게인을
읽어 results.jsonl의 header에 기록하고, 회차마다 힘만 바꿔 측정한다.

동작: 지게차를 N_1 도킹 위치(axle [3.1, 5.26])에 세션 레이어로 옮기고(파일 불변),
포크를 -0.08 m까지 내린 뒤 삽입 상태로 간주한다 (실제 주행 도킹 없이 옮기는 v1 프로브).
힘마다 repeats회: 0.12 m까지 인양 → 2 s 정착 → 실제 리프트 높이·IBC z 변화·도달 여부 기록
→ -0.08 m 하강. 게인 API 이름은 Isaac 5.1 기준 (추정)이라 결과를 읽을 때마다 방법명을 남긴다.
첫 실행 때는 gain_method와 readback 값으로 API가 맞는지 확인하라.

순수 판정 함수(도달 판정 등)는 Isaac 임포트 없이 이 파일에서 바로 테스트한다
(isaac_sim/scripts/tests/test_lift_force_probe.py).

IBC 질량 고정 옵션 (--fixed-ibc-mass-kg 60):
시작 때 대상 IBC(North_1) 질량을 header에 기록한다. 값을 주면 원래 질량으로 한 바퀴 돈 뒤
/World/IBC 아래 모든 탱크 루트 질량을 그 값으로 고정(isaac_common.physics_utils.apply_fixed_mass_kg)
하고 전·후 값을 기록한 뒤 같은 힘 목록을 다시 돈다. 프로세스가 끝나면 씬은 저장되지 않으므로 원복된다.

설정 연결 제안 (forklift_full_cycle.py는 연결하지 않음 — 다른 워커가 수정 중):
키 이름 `fixed_ibc_mass_kg` (null = 끔, 숫자면 그 kg로 고정). 연결 위치는 attach()에서
칸 prim 검증을 마친 직후(forklift_full_cycle.py의 slots 검증 뒤, 팀 cycle 생성 전)에
tank_paths의 각 탱크 루트마다 apply_fixed_mass_kg(stage, path, fixed_ibc_mass_kg)를 부르고
반환값(전·후 질량)을 print로 남기는 것. start(repo)에 인자로 넘겨 _attach_soon이 attach에 전달한다.
"""
import argparse
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
DEFAULT_SCENE = REPO / 'isaac_sim' / 'scenes' / 'forklift_navigation_review.usda'
FORKLIFT_PATH = '/World/Forklift'
IBC_PATHS = ('/World/IBC/Storage/North_1/Base', '/World/IBC/Storage/North_1')
STEP_SEC = 1.0 / 60.0            # leak_clean_headless.py와 같은 고정 스텝
LOWERED_M = -0.08                # forklift_cycle._lift_to 삽입 전 하강 목표
DOCK_AXLE_XY_M = (3.1, 5.26)     # N_1 중심 (3.1, 6.0) - 전륜축→팔레트 0.74 m (forklift_cycle.py:27)
AXLE_TO_BODY_M = 0.65            # forklift_isaac.py _control_step의 축 오프셋
BODY_Z_M = 0.03                  # forklift_navigation_review.usda의 Forklift translate z
RAMP_SEC = 2.0                   # 인양 램프 시간(s, 시뮬레이션). _lift_to 41단계×0.05 s와 비슷
WARMUP_SEC = 2.0
REACHED_TOLERANCE_M = 0.025      # forklift_cycle._lift_to의 ready 허용오차
DEFAULT_FORCES_N = (5000.0, 10000.0, 20000.0)


def parse_force_list(text):
    """'5000,10000,20000' 같은 목록을 양의 유한한 float 튜플로 바꾼다. 잘못되면 ValueError."""
    forces = []
    for part in str(text).split(','):
        part = part.strip()
        if not part:
            continue
        value = float(part)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'힘은 양의 유한한 값이어야 합니다: {part!r}')
        forces.append(value)
    if not forces:
        raise ValueError('힘 목록이 비어 있습니다.')
    return tuple(forces)


def judge_reached(actual_m, target_m, tolerance_m=REACHED_TOLERANCE_M):
    """실제 리프트 높이가 목표 ±tolerance 안에 있으면 True. (단위 m)"""
    if not (math.isfinite(actual_m) and math.isfinite(target_m) and math.isfinite(tolerance_m)):
        raise ValueError('도달 판정에 유한한 수가 필요합니다.')
    if tolerance_m < 0:
        raise ValueError('허용오차는 음수가 될 수 없습니다.')
    return abs(actual_m - target_m) <= tolerance_m


def lift_error_m(actual_m, target_m):
    """목표 - 실제 (m). 양수면 목표보다 못 미친 것."""
    return target_m - actual_m


def is_settled(z_samples_m, tolerance_m=0.002):
    """최근 IBC z 표본 3개가 tolerance 안에 들면 정착한 것으로 본다. (forklift_cycle 안정 조건과 같은 값)"""
    samples = list(z_samples_m)[-3:]
    return len(samples) == 3 and max(samples) - min(samples) <= tolerance_m


def build_mass_phases(fixed_ibc_mass_kg):
    """질량 조건 목록 (순수 함수). None이면 원래 질량만, 값을 주면 원래→고정 순서로 돈다.

    반환: (('original', None), ('fixed_60kg', 60.0)) 같은 (조건이름, 고정질량|None) 튜플.
    """
    if fixed_ibc_mass_kg is None:
        return (('original', None),)
    value = float(fixed_ibc_mass_kg)
    if not math.isfinite(value) or value <= 0:
        raise ValueError('고정 IBC 질량은 양의 유한한 값이어야 합니다 (null이면 끔).')
    label = f'fixed_{value:g}kg'
    return (('original', None), (label, value))


def make_trial_record(*, force_n, trial_index, target_m, actual_lift_m,
                      ibc_z_before_m, ibc_z_after_m, tolerance_m=REACHED_TOLERANCE_M,
                      stiffness_n_per_m=None, gain_method=None, gain_readback=None,
                      mass_condition='original', fixed_ibc_mass_kg=None):
    """결과 한 줄(results.jsonl)을 만든다. 순수 함수라 Isaac 없이 테스트할 수 있다."""
    if trial_index < 0:
        raise ValueError('trial_index는 0 이상이어야 합니다.')
    return {
        'record': 'trial',
        'mass_condition': mass_condition,
        'fixed_ibc_mass_kg': (None if fixed_ibc_mass_kg is None else float(fixed_ibc_mass_kg)),
        'force_n': float(force_n),
        'trial_index': int(trial_index),
        'target_m': float(target_m),
        'actual_lift_m': float(actual_lift_m),
        'lift_error_m': float(lift_error_m(actual_lift_m, target_m)),
        'reached': judge_reached(actual_lift_m, target_m, tolerance_m),
        'tolerance_m': float(tolerance_m),
        'ibc_z_before_m': float(ibc_z_before_m),
        'ibc_z_after_m': float(ibc_z_after_m),
        'ibc_rise_m': float(ibc_z_after_m - ibc_z_before_m),
        'stiffness_n_per_m': (None if stiffness_n_per_m is None else float(stiffness_n_per_m)),
        'gain_method': gain_method,
        'gain_readback': gain_readback,
    }


def validate_config(repeats, settle_sec, target_m, stiffness_n_per_m=None):
    """인자 조합을 검증한다. 잘못되면 ValueError."""
    if repeats < 1:
        raise ValueError('repeats는 1 이상이어야 합니다.')
    if not math.isfinite(settle_sec) or settle_sec < 0:
        raise ValueError('settle_sec는 0 이상의 유한한 값이어야 합니다.')
    if not math.isfinite(target_m):
        raise ValueError('target_m은 유한한 값이어야 합니다.')
    if stiffness_n_per_m is not None and (not math.isfinite(stiffness_n_per_m) or stiffness_n_per_m < 0):
        raise ValueError('stiffness는 0 이상의 유한한 값이어야 합니다.')


def build_arg_parser():
    """standalone 실행용 인자 파서."""
    parser = argparse.ArgumentParser(description='지게차 리프트 힘 측정 프로브 (Isaac standalone)')
    parser.add_argument('--forces', default=','.join(str(int(f)) for f in DEFAULT_FORCES_N),
                        help='힘 목록 N, 쉼표 구분 (기본 5000,10000,20000)')
    parser.add_argument('--repeats', type=int, default=1, help='힘마다 반복 회차 수 (기본 1)')
    parser.add_argument('--target-m', type=float, default=0.12, help='리프트 목표 높이 m (기본 0.12)')
    parser.add_argument('--tolerance-m', type=float, default=REACHED_TOLERANCE_M,
                        help='도달 판정 허용오차 m (기본 0.025)')
    parser.add_argument('--settle-sec', type=float, default=2.0, help='인양 뒤 정착 대기 s (기본 2.0)')
    parser.add_argument('--stiffness', type=float, default=None,
                        help='바꿀 stiffness N/m. 생략하면 원래 값 유지 (기본 None)')
    parser.add_argument('--fixed-ibc-mass-kg', type=float, default=None, dest='fixed_ibc_mass_kg',
                        help='모든 IBC 질량을 이 kg으로 고정해 한 바퀴 더 돈다 (예: 60). 생략하면 원래 질량만')
    parser.add_argument('--out', type=Path, default=Path('results.jsonl'), help='결과 jsonl 경로')
    parser.add_argument('--scene', type=Path, default=DEFAULT_SCENE, help='지게차 씬 usda 경로')
    return parser


def _read_lift_gains(articulation, index):
    """현재 게인을 있는 API로 읽어 dict로 돌려준다. 못 읽는 항목은 None (Isaac 5.1 API 이름은 (추정))."""
    import numpy as np

    out = {}
    for name in ('get_max_efforts', 'get_gains'):
        getter = getattr(articulation, name, None)
        if getter is None:
            out[name] = None
            continue
        try:
            value = getter(joint_indices=np.array([index])) if name == 'get_gains' else getter()
            out[name] = [float(v) for v in np.asarray(value, dtype=float).ravel()] \
                if value is not None else None
        except Exception as error:  # API 시그니처가 버전마다 다르므로 기록만 남긴다
            out[name] = f'error: {error}'
    return out


def _apply_lift_force(stage, articulation, index, force_n, stiffness_n_per_m):
    """실행 중에만 리프트 maxForce(와 필요하면 stiffness)를 바꾼다. 반환: (방법명, 읽어낸 값 dict).

    1순위 Articulation setter, 실패하면 USD 드라이브 속성(세션 레이어). 파일은 저장하지 않는다.
    """
    import numpy as np

    methods = []
    readback = _read_lift_gains(articulation, index)
    setter = getattr(articulation, 'set_max_efforts', None)
    if setter is not None:
        try:
            setter(np.array([float(force_n)]), joint_indices=np.array([index]))
            methods.append('articulation.set_max_efforts')
        except Exception as error:
            methods.append(f'set_max_efforts 실패: {error}')
    if stiffness_n_per_m is not None and hasattr(articulation, 'set_gains'):
        gains = readback.get('get_gains')
        kd = gains[1] if isinstance(gains, list) and len(gains) > 1 else 0.0
        try:
            articulation.set_gains(
                np.array([float(stiffness_n_per_m)]), np.array([kd]),
                joint_indices=np.array([index]))
            methods.append('articulation.set_gains')
        except Exception as error:
            methods.append(f'set_gains 실패: {error}')
    if not methods or all('실패' in m for m in methods):
        methods.append(_apply_via_usd_drive(stage, force_n, stiffness_n_per_m))
    readback.update(_read_lift_gains(articulation, index))
    return '+'.join(methods), readback


def _apply_via_usd_drive(stage, force_n, stiffness_n_per_m):
    """관절 set_max_efforts가 없으면 USD PhysicsDriveAPI 속성으로 바꾼다 (세션 레이어, (추정) linear)."""
    try:
        from pxr import Usd, UsdPhysics
    except Exception as error:
        return f'usd_drive 사용 불가: {error}'
    joint_prim = next((p for p in stage.Traverse() if p.GetName() == 'lift_joint'), None)
    if joint_prim is None:
        return 'usd_drive: lift_joint prim 없음'
    drive = UsdPhysics.DriveAPI(joint_prim, 'linear')
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if drive.GetMaxForceAttr():
            drive.GetMaxForceAttr().Set(float(force_n))
        if stiffness_n_per_m is not None and drive.GetStiffnessAttr():
            drive.GetStiffnessAttr().Set(float(stiffness_n_per_m))
    return 'usd_drive_api(linear)'


def _restore_lift_gains(stage, articulation, index, original):
    """원래 게인으로 되돌린다 (최선 노력. 실패해도 결과를 막지 않는다)."""
    import numpy as np

    efforts = original.get('get_max_efforts')
    if isinstance(efforts, list) and index < len(efforts):
        setter = getattr(articulation, 'set_max_efforts', None)
        if setter is not None:
            try:
                setter(np.array([efforts[index]]), joint_indices=np.array([index]))
            except Exception:
                pass


def run_probe(args):
    """Isaac standalone 본체. GPU PC에서만 실행한다 (이 PC에서는 실행하지 않는다)."""
    import sys
    import time

    sys.path[:0] = [str(HERE)]
    from isaac_common.app import open_stage, start_simulation_app

    app = start_simulation_app(headless=True)
    sim_sec = 0.0
    began = time.monotonic()
    try:
        open_stage(str(args.scene), app)
        import omni.timeline
        import omni.usd
        import omni.tensors as _tensors  # noqa: F841 (물리 뷰 쪽에서 필요해지는 순서 유지)
        import omni.physics.tensors as tensors
        import numpy as np
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from pxr import Usd, UsdGeom
        from isaac_common.physics_utils import (
            apply_fixed_mass_kg, find_ibc_root_paths, read_rigid_mass_kg)

        # 고정 스텝: 프레임마다 STEP_SEC만 나간다 (leak_clean_headless.use_fixed_step과 같음)
        import omni.kit.loop._loop as omni_loop
        runner = omni_loop.acquire_loop_interface()
        runner.set_manual_step_size(STEP_SEC)
        runner.set_manual_mode(True)
        timeline = omni.timeline.get_timeline_interface()
        stage = omni.usd.get_context().get_stage()

        def step():
            nonlocal sim_sec
            if time.monotonic() - began > 3600.0:
                raise RuntimeError('1시간 안에 끝나지 않음')
            app.update()
            if timeline.is_playing():
                sim_sec += STEP_SEC

        def wait(seconds):
            end = sim_sec + seconds
            while sim_sec < end:
                step()

        def lift_now(articulation, index):
            return float(articulation.get_joint_positions()[index])

        def ibc_z():
            cache = UsdGeom.XformCache()
            for path in IBC_PATHS:
                prim = stage.GetPrimAtPath(path)
                if prim:
                    return float(cache.GetLocalToWorldTransform(prim).ExtractTranslation()[2])
            raise RuntimeError(f'IBC prim을 찾지 못함: {IBC_PATHS}')

        def ramp_to(articulation, index, target_m):
            start = lift_now(articulation, index)
            frames = max(1, int(round(RAMP_SEC / STEP_SEC)))
            for i in range(1, frames + 1):
                z = start + (target_m - start) * (i / frames)
                articulation.apply_action(ArticulationAction(
                    joint_positions=np.array([z]), joint_indices=np.array([index])))
                step()
            wait(1.0)

        # 1) 재생 후 포크를 먼저 내린다 (삽입 높이를 만든 뒤에 옮긴다)
        if not timeline.is_playing():
            timeline.play()
        wait(WARMUP_SEC)
        articulation = SingleArticulation(prim_path=FORKLIFT_PATH)
        view = tensors.create_simulation_view('numpy')
        view.set_subspace_roots('/')
        articulation.initialize(physics_sim_view=view)
        index = articulation.get_dof_index('lift_joint')
        if index is None or index < 0:
            raise RuntimeError('lift_joint를 찾지 못함')
        original_gains = _read_lift_gains(articulation, index)
        ramp_to(articulation, index, LOWERED_M)

        # 2) 세션 레이어에서만 도킹 자리로 옮긴다 (씬 파일은 바꾸지 않고 저장도 하지 않는다)
        timeline.stop()
        body_xy = (DOCK_AXLE_XY_M[0], DOCK_AXLE_XY_M[1] - AXLE_TO_BODY_M)
        forklift_prim = stage.GetPrimAtPath(FORKLIFT_PATH)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            forklift_prim.GetAttribute('xformOp:translate').Set(
                (body_xy[0], body_xy[1], BODY_Z_M))
        timeline.play()
        wait(WARMUP_SEC)

        forces = parse_force_list(args.forces)
        mass_phases = build_mass_phases(args.fixed_ibc_mass_kg)
        # 시작 때 대상 IBC 질량 기록 (고정 전 원래값). 못 읽으면 오류만 남기고 진행한다.
        target_ibc_mass_before = None
        for candidate in IBC_PATHS:
            if stage.GetPrimAtPath(candidate):
                try:
                    target_ibc_mass_before = read_rigid_mass_kg(stage, candidate)
                except Exception as error:
                    target_ibc_mass_before = {'path': candidate, 'error': str(error)}
                break
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with out_path.open('w', encoding='utf-8') as stream:
            def emit(record):
                stream.write(json.dumps(record, ensure_ascii=False) + '\n')
                stream.flush()
                print(json.dumps(record, ensure_ascii=False), flush=True)

            emit({
                'record': 'header', 'scene': str(args.scene), 'forces_n': list(forces),
                'repeats': args.repeats, 'target_m': args.target_m,
                'tolerance_m': args.tolerance_m, 'settle_sec': args.settle_sec,
                'stiffness_n_per_m': args.stiffness,
                'ibc_mass_kg': (target_ibc_mass_before or {}).get('rigid_total_kg'),
                'lowered_m': LOWERED_M, 'dock_axle_xy_m': list(DOCK_AXLE_XY_M),
                'original_gains': original_gains,
                'target_ibc_mass_before': target_ibc_mass_before,
                'fixed_ibc_mass_kg': args.fixed_ibc_mass_kg,
                'mass_phases': [{'label': label, 'fixed_ibc_mass_kg': value}
                                for label, value in mass_phases],
            })
            for phase_label, phase_mass in mass_phases:
                if phase_mass is not None:
                    # 모든 IBC 탱크 루트에 고정 적용 (전·후 값 기록). 씬은 저장하지 않는다.
                    roots = find_ibc_root_paths(stage)
                    if not roots:
                        emit({'record': 'ibc_mass_fixed', 'mass_condition': phase_label,
                              'fixed_ibc_mass_kg': phase_mass, 'warning': 'IBC 루트 없음'})
                    for root_path in roots:
                        emit({'record': 'ibc_mass_fixed', 'mass_condition': phase_label,
                              'fixed_ibc_mass_kg': phase_mass,
                              'before_after': apply_fixed_mass_kg(stage, root_path, phase_mass)})
                for force_n in forces:
                    for trial_index in range(args.repeats):
                        method, readback = _apply_lift_force(
                            stage, articulation, index, force_n, args.stiffness)
                        z_before = ibc_z()
                        ramp_to(articulation, index, args.target_m)
                        wait(args.settle_sec)
                        record = make_trial_record(
                            force_n=force_n, trial_index=trial_index, target_m=args.target_m,
                            actual_lift_m=lift_now(articulation, index),
                            ibc_z_before_m=z_before, ibc_z_after_m=ibc_z(),
                            tolerance_m=args.tolerance_m,
                            stiffness_n_per_m=args.stiffness,
                            gain_method=method, gain_readback=readback,
                            mass_condition=phase_label, fixed_ibc_mass_kg=phase_mass)
                        emit(record)
                        ramp_to(articulation, index, LOWERED_M)  # 다음 회차를 위해 내린다
            _restore_lift_gains(stage, articulation, index, original_gains)
        print(f'[리프트 힘 측정] 완료: {out_path}', flush=True)
    finally:
        try:
            import omni.timeline
            omni.timeline.get_timeline_interface().stop()
        except Exception:
            pass
        app.close()


def main():
    """인자를 검증하고 측정한다. Isaac이 없는 환경에서는 순수 함수만 테스트한다."""
    args = build_arg_parser().parse_args()
    forces = parse_force_list(args.forces)  # ValueError면 그대로 죽는다 (인자 오류)
    build_mass_phases(args.fixed_ibc_mass_kg)  # 고정 질량 값 검증 (null이면 통과)
    validate_config(args.repeats, args.settle_sec, args.target_m, args.stiffness)
    if args.tolerance_m < 0 or not math.isfinite(args.tolerance_m):
        raise SystemExit('tolerance-m은 0 이상의 유한한 값이어야 합니다.')
    args.forces = ','.join(str(f) for f in forces)
    run_probe(args)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
