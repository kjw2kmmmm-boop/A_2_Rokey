"""
밸브 잠그기 단독 테스트 (Isaac Sim 5.x Script Editor). ROS·Nav2 없이 Isaac 안에서 한 사이클씩 돌려 본다.

하는 일 (밸브 종류마다 한 번씩, 매번 리셋)
  1. ■ Stop 으로 리셋 → 로봇 앞 DRIVE_DISTANCE_M 지점을 정지점으로 정하고, 그 앞에 시험용 밸브 하나를 만든다
     (손잡이 = 질량·마찰 있는 강체 + 0~90° 회전 관절. valve_sim_setup.ValveHandle 을 그대로 쓴다)
  2. ▶ Play → 팔을 home 자세로 → 로봇 몸체를 정지점까지 밀어서 옮긴다 (바퀴 주행이 아니라 자세를 직접 바꿈)
  3. amr_control_node 와 같은 경로 계산(src/solvent/solvent/arm/valve_close_plan.py)으로
     다가가기 → 잡기 → 90° 돌리기 → 놓기 → 돌아오기
  4. 손잡이 각도를 물리에서 읽어 잠김(close − 10° 이상)인지 판정 → 다음 종류
  끝나면 결과 표를 출력한다 (demo.results 에도 남는다)

밸브 종류 (위치는 정지점 기준 x 앞, y 왼쪽, z 바닥에서 위. 실제 에셋 값을 정지점 기준으로 옮긴 것)
  ibc_outlet  IBC 정면 아래 배출 밸브: 세로 축, 레버를 로봇 쪽으로 90°, 위에서 비스듬히 60° 로 잡음
  ibc_top     IBC 위 밸브: 가로 축, 레버를 위로 90°. ⚠ 실제 높이(1.22 m)는 팔이 닿지 않아 0.9 m 로 낮췄다
  pipe        벽 배관 밸브: 가로 축(로봇 쪽을 향함), 레버를 아래로 90°, 높이 1.5 m

실행 (Script Editor 에 붙여 넣기):
    import sys, importlib
    sys.path.insert(0, '/저장소/isaac_sim/scripts')
    import valve_sim_setup, valve_test_demo as t
    importlib.reload(valve_sim_setup); importlib.reload(t)
    demo = t.run_all()                   # 새 스테이지(바닥+로봇)를 만들고 세 종류를 차례로. 열린 씬은 닫힌다
    # 이미 로봇이 있는 씬에서 하려면 (로봇 앞 1.5 m 비우기): demo = t.start(),  하나만: t.start(['pipe'])
    demo.stop()                          # 중간에 멈추기 (팔을 지금 자세에 세움)
  ⚠ 시험 밸브(/World/ValveTest, /World/ValveSim)가 스테이지에 들어가므로 끝나고 Ctrl+S 로 저장하지 않는다

한계 (Isaac 에서 처음 돌릴 때 확인할 것)
  - 팔·그리퍼 값은 src/solvent/config/amr_control.yaml 을 쓴다: finger_joint 방향(0=벌림?)과 tcp_offset_m 미확인
  - 몸체 이동은 순간이동을 잘게 나눈 것이라 바퀴·Nav2 는 시험하지 않는다
  - ROS 노드(amr_control_node)는 쓰지 않는다. 경로 계산 코드만 같다
"""
from collections import deque
import dataclasses
import importlib
import math
import sys
from pathlib import Path

import numpy as np

from isaac_common import articulation_utils, physics_utils as phys, sim_loop, usd_utils as usd
from isaac_common.transform_utils import make_pose as make_pose_wxyz
import valve_sim_setup as valve_sim

# ── 설정 ──────────────────────────────────────────────────
REPO_ROOT = Path(__file__).resolve().parents[2]
SOLVENT_SRC = REPO_ROOT / 'src' / 'solvent'             # 경로 계산 코드 (ROS 없이 numpy 만 씀)
AMR_CONTROL_FILE = SOLVENT_SRC / 'config' / 'amr_control.yaml'
TEST_ROOT = '/World/ValveTest'
ROBOT_PATH = None                  # None 이면 joint_1 이 있는 articulation root 들을 찾아 차례로 시도한다
BASE_LINK_NAME = 'base_link'
BASE_MOUNT_JOINT = 'FixedJoint_Base_M0609'   # main_robot.usd: 몸체(body0) ↔ 팔 받침. 몸체 찾을 때 먼저 본다
DRIVE_DISTANCE_M = 1.0             # 시작 자리에서 정지점까지 앞으로 가는 거리
DRIVE_SPEED_MPS = 0.3
WARMUP_SEC = 0.5                   # 재생 직후 물리가 자리 잡기를 기다리는 시간
SETTLE_AFTER_DRIVE_SEC = 0.5
VALVE_CLOSED_TOLERANCE_DEG = 10.0  # amr_control.yaml valve_closed_tolerance_deg 와 같게
HANDLE_MASS_KG = 0.3
LEVER_SECTION_M = (0.02, 0.025)    # 레버 단면 (손가락이 닫히는 방향 폭, 다른 쪽 폭)
STEM_RADIUS_M = 0.01
STEM_LENGTH_M = 0.05
BODY_SIZE_M = 0.05                 # 밸브 몸통 (월드에 고정, 충돌만)
DEFAULT_ROBOT_USD = REPO_ROOT / 'isaac_sim' / 'assets' / 'Collected_main_robot' / 'main_robot.usd'
TEST_ROBOT_PRIM = '/World/Robot'   # run_all 이 로봇을 놓는 자리 (원점, +x 를 봄)
GROUND_SIZE_M = 20.0
# 그리퍼: 에셋에는 그리퍼 관절이 없어서(청소 데모와 같이) RG2 규격 평행 2지 그리퍼를 link_6 에 직접 단다.
# 손바닥 길이는 TCP 가 amr_control.yaml tcp_offset_m(RG2 0.19 m)에 오도록 맞춘다
GRIPPER_ROOT = '/World/ValveTestGripper'
TCP_FROM_FINGER_TIP_M = 0.022      # 손가락 끝 → TCP(레버 가운데). 레버 반높이 12.5 mm + 턱 6 mm + 여유
GRIP_SQUEEZE_M = 0.008             # 닫힘 목표를 레버 면보다 이만큼 안쪽으로 (실제 힘은 maxForce 40 N 로 제한)
GRIP_WIDTH_TOL_M = (0.004, 0.006)  # 쥔 뒤 손가락 사이가 레버 폭 -4 mm ~ +6 mm 면 잡힘
FINGER_STIFFNESS_N_PER_M = 5000.0
FINGER_DAMPING_N_S_PER_M = 150.0
PAD_FRICTION = (1.0, 0.9)
HIDE_ASSET_HAND = True             # 에셋 손(있으면)을 숨기고 충돌을 끈다
PHYSICS_HZ = 120                   # 마찰 잡기가 떨리지 않게 물리 계산 횟수를 이 이상으로
# 몸체: Ridgeback 은 dummy 관절(x·y 직선, z 회전)로 움직인다. 드라이브가 약하면 이 값으로 위치를 잡아 준다
BASE_DRIVE = {'linear': (1.0e5, 1.0e4), 'angular': (1.0e4, 1.0e3)}   # (stiffness, damping)

# 정지점 기준 시험 밸브. lever_dir·lever_len_m 로 레버를 만들고 잡는 점 = 레버 무게중심
VALVE_TYPES = {
    'ibc_outlet': {
        'note': 'IBC 정면 아래 배출 밸브 (세로 축, 레버를 로봇 쪽으로 90°)',
        'pivot_m': [0.85, 0.0, 0.364], 'axis': [0.0, 0.0, -1.0],
        'lever_dir': [0.0, -1.0, 0.0], 'lever_len_m': 0.08,
        'approach': [0.5, 0.0, -0.866], 'jaw': [-0.866, 0.0, -0.5],
    },
    'ibc_top': {
        'note': 'IBC 위 밸브 (가로 축, 레버를 위로 90°). 실제 1.22 m 는 닿지 않아 0.9 m 로 낮춤',
        'pivot_m': [0.70, 0.0, 0.90], 'axis': [0.0, 1.0, 0.0],
        'lever_dir': [-1.0, 0.0, 0.0], 'lever_len_m': 0.09,
        'approach': [0.707, 0.0, -0.707], 'jaw': [0.0, 1.0, 0.0],
    },
    'pipe': {
        'note': '벽 배관 밸브 (가로 축, 레버를 아래로 90°, 1.5 m)',
        'pivot_m': [0.85, 0.0, 1.5], 'axis': [1.0, 0.0, 0.0],
        'lever_dir': [0.0, -1.0, 0.0], 'lever_len_m': 0.226,
        'approach': [1.0, 0.0, 0.0], 'jaw': [0.0, 0.0, 1.0],
    },
}
CLOSE_ANGLE_DEG = 90.0

_PLAN_FILES = [SOLVENT_SRC / 'solvent' / 'arm' / n for n in ('valve_close_plan.py', 'm0609_kinematics.py')]
_missing = [str(p) for p in _PLAN_FILES + [AMR_CONTROL_FILE] if not p.is_file()]
if _missing:
    raise ImportError('밸브 테스트에 필요한 파일이 없습니다 (valve_test_files.tar.gz 를 저장소 루트에서 풀었는지 확인): '
                      + ', '.join(_missing))
if str(SOLVENT_SRC) not in sys.path:
    sys.path.insert(0, str(SOLVENT_SRC))
# Isaac 을 켠 뒤에 파일을 넣었으면 Python 의 폴더 목록 캐시가 옛것이라 못 찾는다
importlib.invalidate_caches()
from solvent.arm import valve_close_plan as plan_lib  # noqa: E402,I100
from solvent.arm.m0609_kinematics import ArmModel, make_pose  # noqa: E402,I100


class StepFailed(RuntimeError):
    """한 사이클이 실패한 이유 (다음 종류로 넘어간다)."""


# ── 순수 계산 (Isaac 없이 테스트) ─────────────────────────
def stop_pose(x_m: float, y_m: float, yaw_rad: float) -> np.ndarray:
    """바닥(z=0) 위 정지점 4x4."""
    pose = np.eye(4)
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    pose[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    pose[:3, 3] = [x_m, y_m, 0.0]
    return pose


def valve_item(type_name: str, stop: tuple, valve_id: str) -> dict:
    """
    시험 밸브 하나를 월드 기준 설정 dict 로 (valves.yaml 항목과 같은 형식 + lever 정보).

    stop: (x_m, y_m, yaw_rad) 정지점. 반환 dict 는 plan_lib.valve_from_dict 와 valve_sim.ValveHandle 둘 다에 쓴다.
    """
    kind = VALVE_TYPES[type_name]
    pose = stop_pose(*stop)
    rot = pose[:3, :3]

    def point(p):
        return (pose @ np.append(np.asarray(p, float), 1.0))[:3]

    lever_dir = np.asarray(kind['lever_dir'], float)
    pivot = point(kind['pivot_m'])
    grasp = point(np.asarray(kind['pivot_m'], float) + lever_dir * kind['lever_len_m'] / 2.0)
    return {
        'note': kind['note'],
        'pivot_m': pivot.tolist(),
        'axis': (rot @ np.asarray(kind['axis'], float)).tolist(),
        'grasp_m': grasp.tolist(),
        'approach': (rot @ np.asarray(kind['approach'], float)).tolist(),
        'jaw': (rot @ np.asarray(kind['jaw'], float)).tolist(),
        'lever_dir': (rot @ lever_dir).tolist(),
        'lever_len_m': float(kind['lever_len_m']),
        'close_angle_deg': CLOSE_ANGLE_DEG,
        'stop': {'x_m': stop[0], 'y_m': stop[1], 'yaw_deg': math.degrees(stop[2])},
        'sim': {'prim': f'{TEST_ROOT}/{valve_id}/Asset', 'parts': ['Stem', 'Lever'],
                'body0': '', 'handle_mass_kg': HANDLE_MASS_KG},
    }


def _frame(x: np.ndarray, y_hint: np.ndarray, origin: np.ndarray) -> np.ndarray:
    """4x4 자세: x 축 방향, y 쪽 방향(직교화), 원점 (도형 배치용)."""
    x = x / np.linalg.norm(x)
    y = y_hint - (y_hint @ x) * x
    y /= np.linalg.norm(y)
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack([x, y, np.cross(x, y)])
    frame[:3, 3] = origin
    return frame


def shape_poses(item: dict) -> dict:
    """
    레버·스템·몸통 도형의 월드 자세(크기 포함 4x4). 키: Lever(cube), Stem(cylinder z축), Body(cube).

    레버: 길이 방향 = lever_dir, 손가락이 닫히는 방향(jaw) 폭 = LEVER_SECTION_M[0].
    """
    pivot = np.asarray(item['pivot_m'], float)
    axis = np.asarray(item['axis'], float)
    lever_dir = np.asarray(item['lever_dir'], float)
    jaw = np.asarray(item['jaw'], float)
    length = item['lever_len_m']
    lever = _frame(lever_dir, jaw, pivot + lever_dir * length / 2.0)
    lever = lever @ np.diag([length, LEVER_SECTION_M[0], LEVER_SECTION_M[1], 1.0])
    # 스템: 레버에서 몸통 쪽(회전축 + 방향)으로. cylinder 는 z 축이라 z = axis 가 되게 (x=레버, y=axis×레버)
    stem = _frame(lever_dir, np.cross(axis, lever_dir), pivot + axis * STEM_LENGTH_M / 2.0)
    body = make_pose(pivot + axis * (STEM_LENGTH_M + BODY_SIZE_M / 2.0)) @ np.diag([BODY_SIZE_M] * 3 + [1.0])
    return {'Lever': lever, 'Stem': stem, 'Body': body}


def _yaw(pose: np.ndarray) -> float:
    return math.atan2(pose[1, 0], pose[0, 0])


def _smoothstep(s: float) -> float:
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


@dataclasses.dataclass
class GripperGeometry:
    """
    link_6 에 다는 평행 2지 그리퍼 (청소 데모와 같은 RG2 규격 치수, m·kg·N). 프레임 = link_6 플랜지.

    z = 손가락 쪽, x = 손가락이 닫히는 방향. 손가락 안쪽 끝에 턱(lip)이 있다.
    """

    palm_size_m: tuple = (0.09, 0.06, 0.05)
    finger_m: tuple = (0.012, 0.030, 0.075)      # 두께(x), 폭(y), 길이
    lip_m: tuple = (0.007, 0.006)                # 턱 길이(x), 높이
    stroke_m: float = 0.110                      # 최대 벌림
    open_m: float = 0.070                        # 다가갈 때 벌림
    grip_force_n: float = 40.0                   # 손가락 하나 최대 힘
    finger_mass_kg: float = 0.08
    palm_mass_kg: float = 0.5


def gripper_geometry(tcp_offset_m: float) -> GripperGeometry:
    """손바닥 길이만 바꿔 TCP 가 tcp_offset_m(link_6 기준, m)에 오게 한다 (amr_control.yaml 과 같은 TCP)."""
    base = GripperGeometry()
    palm_z = tcp_offset_m - base.finger_m[2] + TCP_FROM_FINGER_TIP_M
    if palm_z < 0.02:
        raise ValueError(f'tcp_offset_m {tcp_offset_m} 이 너무 짧습니다 (손가락 길이 {base.finger_m[2]} m)')
    return dataclasses.replace(base, palm_size_m=(base.palm_size_m[0], base.palm_size_m[1], palm_z))


def _load_arm_config() -> dict:
    import yaml
    data = yaml.safe_load(AMR_CONTROL_FILE.read_text(encoding='utf-8'))
    return data['amr_control_node']['ros__parameters']


# ── Isaac ─────────────────────────────────────────────────
def _spawn_valve(stage, valve_id: str, item: dict, material) -> 'valve_sim.ValveHandle':
    """도형(레버·스템 = 손잡이 원본, 몸통 = 고정 충돌)을 만들고 ValveHandle 로 강체+관절을 단다."""
    from pxr import UsdGeom
    root = f'{TEST_ROOT}/{valve_id}'
    usd.remove_prim_if_exists(stage, root)
    UsdGeom.Xform.Define(stage, f'{root}/Asset')
    poses = shape_poses(item)
    for name, kind in (('Lever', 'cube'), ('Stem', 'cylinder'), ('Body', 'cube')):
        path = f'{root}/Asset/{name}' if name != 'Body' else f'{root}/{name}'
        if kind == 'cube':
            geom = UsdGeom.Cube.Define(stage, path)
            geom.CreateSizeAttr(1.0)
        else:
            geom = UsdGeom.Cylinder.Define(stage, path)
            geom.CreateRadiusAttr(STEM_RADIUS_M)
            geom.CreateHeightAttr(STEM_LENGTH_M)
            geom.CreateAxisAttr('Z')
        color = (0.85, 0.1, 0.1) if name == 'Lever' else (0.6, 0.6, 0.6)
        geom.CreateDisplayColorAttr([color])
        usd.set_matrix_pose(geom.GetPrim(), poses[name])
        phys.add_collision(geom.GetPrim())
    defaults = {'joint_damping': 0.02, 'joint_friction': 0.05}
    return valve_sim.ValveHandle(stage, valve_id, item, defaults, material)


def _articulation_roots(stage) -> list:
    """스테이지의 articulation root 경로 전부 (시험 밸브 제외)."""
    from pxr import UsdPhysics
    return [p.GetPath().pathString for p in stage.Traverse()
            if p.HasAPI(UsdPhysics.ArticulationRootAPI) and not p.GetPath().pathString.startswith(TEST_ROOT)]


def _arm_root_candidates(stage) -> list:
    """
    joint_1 을 품은 articulation root 후보. 깊은 경로 먼저.

    main_robot.usd 처럼 몸체(Ridgeback)와 팔(M0609)이 각자 root 를 가지면 바깥 root 에는 팔 관절이 없을 수 있어서
    하나로 정하지 않고 Play 뒤 실제 관절 이름(dof_names)으로 고른다.
    """
    if ROBOT_PATH:
        return [ROBOT_PATH]
    roots = [r for r in _articulation_roots(stage)
             if articulation_utils.find_joints(stage.GetPrimAtPath(r), ['joint_1'])]
    if not roots:
        raise RuntimeError('joint_1 이 있는 로봇(articulation root)이 스테이지에 없습니다. main_robot.usd 를 놓거나 '
                           'ROBOT_PATH 를 정하세요')
    return sorted(roots, key=lambda r: r.count('/'), reverse=True)


def _robot_model_path(stage, arm_roots: list) -> str:
    """로봇 전체를 품은 prim: run_all 의 /World/Robot, 아니면 가장 바깥 후보 root."""
    if stage.GetPrimAtPath(TEST_ROBOT_PRIM).IsValid() and all(r.startswith(TEST_ROBOT_PRIM) for r in arm_roots):
        return TEST_ROBOT_PRIM
    return min(arm_roots, key=lambda r: r.count('/'))


def _find_base_body(stage, model_path: str) -> str:
    """몸체 강체 경로: BASE_MOUNT_JOINT 의 body0, 없으면 가장 얕은 base_link 강체."""
    from pxr import UsdPhysics
    model = stage.GetPrimAtPath(model_path)
    mount = articulation_utils.find_joints(model, [BASE_MOUNT_JOINT]).get(BASE_MOUNT_JOINT)
    if mount is not None:
        body0, _ = articulation_utils.joint_bodies(mount)
        if body0 and stage.GetPrimAtPath(body0).IsValid():
            return body0
    links = [p.GetPath().pathString for p in usd.iter_descendants(model)
             if p.GetName() == BASE_LINK_NAME and p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not links:
        raise RuntimeError(f'{model_path} 아래에서 몸체({BASE_MOUNT_JOINT} 또는 {BASE_LINK_NAME})를 찾지 못했습니다')
    return min(links, key=lambda p: p.count('/'))


def _connected_bodies(pairs: list, start: str, blocked: set) -> set:
    """관절로 이어진 강체를 start 부터 모은다 (blocked 로는 넘어가지 않음). 에셋 손 찾기용."""
    neighbors = {}
    for body0, body1 in pairs:
        neighbors.setdefault(body0, set()).add(body1)
        neighbors.setdefault(body1, set()).add(body0)
    found, queue = {start}, deque([start])
    while queue:
        for nxt in neighbors.get(queue.popleft(), ()):
            if nxt not in found and nxt not in blocked:
                found.add(nxt)
                queue.append(nxt)
    return found


def _base_joint_key(name: str, axis: str) -> str:
    """
    Pick 'x'|'y'|'yaw' from the dummy joint name (e.g. dummy_base_prismatic_y_joint), else the axis name.

    ridgeback_m0609.usd 의 y 관절은 프레임을 90° 돌려 축 값이 'X' 라서 축만 보면 x 와 겹친다.
    """
    lowered = name.lower()
    for key, words in (('yaw', ('revolute', 'yaw', '_z_joint')), ('y', ('prismatic_y', '_y_joint')),
                       ('x', ('prismatic_x', '_x_joint'))):
        if any(word in lowered for word in words):
            return key
    return axis.lower()


def prepare_base_joints(model, log_tag: str = '밸브테스트') -> dict:
    """
    Ridgeback dummy 관절(x·y prismatic, z revolute)을 찾는다 → {'x'|'y'|'yaw': 관절 이름}.

    위치를 잡을 드라이브가 없으면 BASE_DRIVE 로 켠다 (열린 씬에만, 저장하지 않음). 누출 확인 테스트도 같이 쓴다.
    """
    from pxr import UsdPhysics
    joints = {}
    for name, prim in articulation_utils.find_joints(model).items():
        if 'dummy' not in name.lower():
            continue
        if prim.IsA(UsdPhysics.PrismaticJoint):
            axis = str(UsdPhysics.PrismaticJoint(prim).GetAxisAttr().Get())
            key, kind = _base_joint_key(name, axis), 'linear'
        elif prim.IsA(UsdPhysics.RevoluteJoint):
            key, kind = 'yaw', 'angular'
        else:
            continue
        if key not in ('x', 'y', 'yaw') or key in joints:
            continue
        joints[key] = name
        drive = UsdPhysics.DriveAPI.Apply(prim, kind)
        stiffness = drive.GetStiffnessAttr().Get() if drive.GetStiffnessAttr() else None
        if not stiffness:
            drive.CreateTypeAttr('force')
            drive.CreateStiffnessAttr(BASE_DRIVE[kind][0])
            drive.CreateDampingAttr(BASE_DRIVE[kind][1])
            print(f'[{log_tag}] 몸체 관절 {name} 드라이브가 없어 위치 고정용으로 켬 (이 씬에만, 저장 안 함)')
    if not {'x', 'y'} <= set(joints):
        print(f'[{log_tag}] ⚠ 몸체 dummy x·y 관절을 못 찾음 ({joints}) → 몸체를 통째로 옮기는 방식으로 이동')
    return joints


def _set_linear_target(joint_prim, position_m: float) -> None:
    from pxr import UsdPhysics
    UsdPhysics.DriveAPI(joint_prim, 'linear').GetTargetPositionAttr().Set(float(position_m))


def _hide_bodies(stage, paths: list) -> None:
    """강체들을 숨기고 충돌을 끈다 (관절·질량은 그대로 둔다: 팔 구조를 바꾸지 않으려고)."""
    from pxr import UsdGeom, UsdPhysics
    for path in paths:
        prim = stage.GetPrimAtPath(path)
        UsdGeom.Imageable(prim).MakeInvisible()
        for child in usd.iter_descendants(prim):
            if child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)


def _set_physics_rate(stage) -> None:
    """물리 계산 횟수를 PHYSICS_HZ 이상으로 (마찰로 쥔 레버가 떨리지 않게)."""
    from pxr import PhysxSchema, UsdPhysics
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Scene):
            api = PhysxSchema.PhysxSceneAPI.Apply(prim)
            attr = api.GetTimeStepsPerSecondAttr()
            now = attr.Get() if attr and attr.HasAuthoredValue() else 60
            if now < PHYSICS_HZ:
                api.CreateTimeStepsPerSecondAttr(PHYSICS_HZ)
                print(f'[밸브테스트] 물리 {now} → {PHYSICS_HZ} 회/초')
            return
    print('[밸브테스트] ⚠ PhysicsScene 이 없습니다 (run_all 을 쓰거나 Create > Physics > Physics Scene)')


class ValveTestDemo:
    """밸브 종류마다 리셋 → 생성 → 이동 → 잠그기 → 판정. stop() 으로 중간에 멈춘다."""

    def __init__(self, types=None):
        """설정을 읽고 로봇을 찾은 뒤 첫 사이클을 시작한다."""
        import omni.timeline
        self.types = list(types or VALVE_TYPES)
        unknown = [t for t in self.types if t not in VALVE_TYPES]
        if unknown:
            raise ValueError(f'모르는 밸브 종류: {unknown} (가능: {list(VALVE_TYPES)})')
        cfg = _load_arm_config()
        self.arm_names = list(cfg['arm_joint_names'])
        self.gripper_settle_sec = float(cfg['gripper_settle_sec'])
        self.gripper = gripper_geometry(float(cfg['tcp_offset_m']))
        self.home = np.array(cfg['home_joints_rad'], float)
        self.seeds = np.array(cfg['ik_seeds_rad'], float).reshape(-1, 6)
        self.speed = float(cfg['max_joint_speed_rad_s'])
        self.tolerance = float(cfg['joint_tolerance_rad'])
        self.settle_timeout = float(cfg['settle_timeout_sec'])
        self.model = ArmModel(make_pose(cfg['arm_mount_xyz_m']), tcp_offset_m=float(cfg['tcp_offset_m']))
        self.options = plan_lib.PlanOptions(
            pre_grasp_m=float(cfg['pre_grasp_m']), turn_steps=int(cfg['turn_steps']),
            body_half_m=tuple(cfg['body_half_m']), deck_top_m=float(cfg['deck_top_m']),
            body_margin_m=float(cfg['body_margin_m']))

        self.timeline = omni.timeline.get_timeline_interface()
        self.stage = usd.get_stage()
        self.arm_candidates = _arm_root_candidates(self.stage)
        self.robot_path = _robot_model_path(self.stage, self.arm_candidates)
        self.base_path = _find_base_body(self.stage, self.robot_path)
        self.art = None
        self.movers = []                       # 몸체 이동 때 같이 옮길 articulation 들 (dummy 관절이 없을 때)
        self.base_joints = {}                  # {'x'|'y'|'yaw': 관절 이름} Ridgeback dummy 관절
        self._prepared = False
        self.handle = None
        self.dt = 1.0 / 60.0
        self._need_play = False
        self.results = []
        self._job = self._run()
        self.loop = sim_loop.UpdateLoop(self._on_update, 'valve_test', only_while_playing=False).start()
        print(f'[밸브테스트] 로봇 {self.robot_path}, 팔 root 후보 {self.arm_candidates}, 몸체 {self.base_path}, '
              f'종류 {self.types}')

    # ── 프레임 ──
    def _on_update(self, dt: float) -> None:
        if self._need_play and not self.timeline.is_playing():
            return                              # 사용자가 일시정지함: 시간도 같이 멈춘다
        self.dt = dt
        try:
            next(self._job)
        except StopIteration:
            self.loop.stop()
            self._print_summary()

    def _wait(self, seconds: float):
        elapsed = 0.0
        while elapsed < seconds:
            yield
            elapsed += self.dt

    # ── 흐름 ──
    def _run(self):
        for index, type_name in enumerate(self.types):
            valve_id = f'Test_{type_name}'
            failed = False
            try:
                yield from self._reset_and_spawn(type_name, valve_id)
                angle = yield from self._close_cycle(valve_id)
                closed = angle >= math.radians(CLOSE_ANGLE_DEG - VALVE_CLOSED_TOLERANCE_DEG)
                message = f'{"잠김 확인" if closed else "덜 잠김"} ({math.degrees(angle):.0f}°)'
                self.results.append((type_name, closed, message))
            except (StepFailed, ValueError) as error:
                self._hold()
                self.results.append((type_name, False, str(error)))
                failed = True
            print(f'[밸브테스트][{index + 1}/{len(self.types)}][{type_name}] '
                  f'{"실패" if failed else "끝"}: {self.results[-1][2]}')
            yield from self._wait(1.0)

    def _reset_and_spawn(self, type_name: str, valve_id: str):
        self._need_play = False
        self.art = None
        self.timeline.stop()                    # 로봇·물리를 처음 자세로 되돌린다
        while self.timeline.is_playing():
            yield
        yield
        usd.remove_prim_if_exists(self.stage, TEST_ROOT)
        for name in VALVE_TYPES:                # valve_sim_setup 의 다른 밸브는 그대로 둔다
            usd.remove_prim_if_exists(self.stage, f'{valve_sim.SIM_ROOT}/Test_{name}')
        if not self._prepared:
            self._prepare_robot()
        material = phys.make_physics_material(self.stage, f'{TEST_ROOT}/HandleFriction', 0.9, 0.8)
        start = usd.world_transform(self.stage, self.base_path)
        yaw = _yaw(start)
        stop = (start[0, 3] + DRIVE_DISTANCE_M * math.cos(yaw),
                start[1, 3] + DRIVE_DISTANCE_M * math.sin(yaw), yaw)
        item = valve_item(type_name, stop, valve_id)
        self.spec = plan_lib.valve_from_dict(valve_id, item)
        self.handle = _spawn_valve(self.stage, valve_id, item, material)
        self.stop_xy = np.array(stop[:2])
        print(f'[밸브테스트][{type_name}] {item["note"]} → 정지점 ({stop[0]:.2f}, {stop[1]:.2f}), '
              f'잡는 점 {np.round(item["grasp_m"], 3).tolist()}')
        self.timeline.play()
        self._need_play = True
        while not self.timeline.is_playing():
            yield
        yield from self._wait(WARMUP_SEC)
        self._init_articulation()

    def _close_cycle(self, valve_id: str):
        yield from self._follow([self._arm_q(), self.home], 'HOME')
        yield from self._drive()
        base = self._body_world(self.base_path)
        plan = plan_lib.plan_valve_close(self.model, self.spec, base, self._arm_q(), self.home,
                                         self.seeds, self.options)
        print(f'[밸브테스트][{valve_id}] 경로 계산 완료 (IK 시작 자세 #{plan.seed_index})')
        yield from self._gripper(False)
        for stage_name, path, gripper in plan.stages:
            yield from self._follow(path, stage_name)
            if gripper == 'close':
                yield from self._gripper(True)
                self._check_grasp()
            elif gripper == 'open':
                angle = self.handle.angle_rad(self._body_world)
                print(f'[밸브테스트][{valve_id}] 돌린 뒤 각도 {math.degrees(angle):.0f}°, 놓기')
                yield from self._gripper(False)
        return self.handle.angle_rad(self._body_world)

    # ── 로봇 ──
    def _init_articulation(self) -> None:
        """로봇 안 articulation 을 모두 열고, 팔·그리퍼 관절이 다 있는 것을 팔로 쓴다."""
        from isaacsim.core.prims import SingleArticulation
        wanted = self.arm_names
        roots = [r for r in _articulation_roots(self.stage) if r.startswith(self.robot_path)]
        roots = sorted(set(roots) | set(self.arm_candidates), key=lambda r: r.count('/'), reverse=True)
        self.art, self.movers, seen = None, [], {}
        for index, root in enumerate(roots):
            try:
                art = SingleArticulation(prim_path=root, name=f'valve_test_{index}')
                art.initialize()
                names = list(art.dof_names or [])
            except Exception as error:  # noqa: B902 - 안쪽 root 는 PhysX 가 articulation 으로 안 볼 수 있다
                seen[root] = f'열지 못함 ({type(error).__name__}: {error})'
                continue
            seen[root] = names
            self.movers.append(art)
            if self.art is None and all(n in names for n in wanted):
                self.art = art
                self.arm_idx = np.array([names.index(n) for n in self.arm_names])
                self.base_idx = {key: names.index(n) for key, n in self.base_joints.items() if n in names}
                print(f'[밸브테스트] 팔 articulation: {root}, 몸체 관절 {self.base_joints}')
        if self.art is None:
            for root, names in seen.items():
                print(f'[밸브테스트] {root} 관절: {names}')
            raise StepFailed(f'팔 관절 {wanted} 이 다 있는 articulation 이 없습니다. 위 관절 이름을 보고 '
                             'amr_control.yaml 의 arm_joint_names 를 맞추세요')
        self._report_mount()

    def _report_mount(self) -> None:
        """실제 팔 받침 위치(몸체 기준)를 출력한다: amr_control.yaml arm_mount_xyz_m 과 다르면 경로 계산이 어긋난다."""
        joint = articulation_utils.find_joints(self.stage.GetPrimAtPath(self.robot_path), ['joint_1']).get('joint_1')
        body0 = articulation_utils.joint_bodies(joint)[0] if joint is not None else None
        if not body0:
            return
        mount = np.linalg.inv(self._body_world(self.base_path)) @ self._body_world(body0)
        expected = self.model.mount[:3, 3]
        print(f'[밸브테스트] 팔 받침(몸체 기준) 실제 {np.round(mount[:3, 3], 3).tolist()}, '
              f'설정 {np.round(expected, 3).tolist()}')

    def _body_world(self, path: str) -> np.ndarray:
        # valve_sim_setup 과 같은 읽기 (물리 실행 중 값). 그 메서드는 self.stage 만 쓴다
        return valve_sim.ValveSim._body_world(self, path)

    def _positions(self) -> np.ndarray:
        return np.asarray(self.art.get_joint_positions(), float)

    def _arm_q(self) -> np.ndarray:
        return self._positions()[self.arm_idx]

    def _command(self, q: np.ndarray, indices: np.ndarray) -> None:
        from isaacsim.core.utils.types import ArticulationAction
        self.art.apply_action(ArticulationAction(joint_positions=np.asarray(q, float), joint_indices=indices))

    def _hold(self) -> None:
        """팔을 지금 자세에 세운다 (실패·중단 때)."""
        if self.art is not None:
            try:
                self._command(self._arm_q(), self.arm_idx)
            except Exception as error:  # noqa: B902 - 멈추는 중이라 어떤 오류든 알리기만 한다
                print(f'[밸브테스트] ⚠ 팔 세우기 실패: {error}')

    def _follow(self, path, stage_name: str):
        stage_path = plan_lib.StagePath(path, self.speed)
        elapsed = 0.0
        while elapsed < stage_path.duration_sec:
            elapsed += self.dt
            self._command(stage_path.sample(elapsed), self.arm_idx)
            yield
        waited = 0.0
        while np.abs(self._arm_q() - stage_path.end).max() > self.tolerance:
            waited += self.dt
            if waited > self.settle_timeout:
                error = np.degrees(np.abs(self._arm_q() - stage_path.end).max())
                raise StepFailed(f'[{stage_name}] 팔이 목표 자세에 가지 못함 (최대 오차 {error:.1f}°, 무언가에 막힘?)')
            yield
        print(f'[밸브테스트] {stage_name} 끝 ({stage_path.duration_sec:.1f}s)')

    def _gripper(self, close: bool):
        """손가락 드라이브 목표를 바꾸고 기다린다 (닫힘: 레버 면보다 GRIP_SQUEEZE_M 안쪽, 힘은 maxForce 로 제한)."""
        half = (LEVER_SECTION_M[0] / 2 - GRIP_SQUEEZE_M) if close else self.gripper.open_m / 2
        for joint, side in self.finger_joints:
            _set_linear_target(joint, side * half)
        yield from self._wait(self.gripper_settle_sec)

    def _finger_gap_m(self) -> float:
        """두 손가락 안쪽 면 사이 거리 (m, 손바닥 x 방향)."""
        palm = self._body_world(self.palm_path)
        xs = [(np.linalg.inv(palm) @ self._body_world(path))[0, 3] for path in self.finger_paths]
        return float(xs[0] - xs[1])

    def _check_grasp(self) -> None:
        gap = self._finger_gap_m()
        low, high = LEVER_SECTION_M[0] - GRIP_WIDTH_TOL_M[0], LEVER_SECTION_M[0] + GRIP_WIDTH_TOL_M[1]
        print(f'[밸브테스트] 손가락 사이 {gap * 1000:.1f} mm (레버 폭 {LEVER_SECTION_M[0] * 1000:.0f} mm)')
        if not low <= gap <= high:
            what = '빈손으로 닫힘' if gap < low else '레버에 걸려 덜 닫힘'
            raise StepFailed(f'손잡이를 못 잡음 ({what}, 손가락 사이 {gap * 1000:.1f} mm)')

    # ── 준비 (멈춘 상태에서 한 번) ──
    def _prepare_robot(self) -> None:
        """물리 횟수, 에셋 손 숨기기, 그리퍼 달기, 몸체 dummy 관절 드라이브를 준비한다."""
        from pxr import UsdPhysics
        _set_physics_rate(self.stage)
        model = self.stage.GetPrimAtPath(self.robot_path)
        arm = articulation_utils.require_joints(model, self.arm_names)
        bodies = {name: articulation_utils.joint_bodies(prim) for name, prim in arm.items()}
        self.link6_path = bodies[self.arm_names[-1]][1]
        arm_bodies = {b for pair in bodies.values() for b in pair if b} - {self.link6_path}
        pairs = []
        for prim in usd.iter_descendants(model):
            if prim.IsA(UsdPhysics.Joint):
                body0, body1 = articulation_utils.joint_bodies(prim)
                if body0 and body1:
                    pairs.append((body0, body1))
        self.hand_paths = sorted(_connected_bodies(pairs, self.link6_path, arm_bodies) - {self.link6_path})
        if HIDE_ASSET_HAND and self.hand_paths:
            _hide_bodies(self.stage, self.hand_paths)
            print(f'[밸브테스트] 에셋 손 숨김: {[p.rsplit("/", 1)[-1] for p in self.hand_paths]}')
        self._make_gripper()
        self._prepare_base_joints(model)
        self._prepared = True

    def _make_gripper(self) -> None:
        """link_6 에 손바닥(고정 관절) + 손가락 두 개(x 방향 prismatic, 힘 제한)를 단다 (청소 데모 그리퍼와 같은 구조)."""
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
        g = self.gripper
        usd.remove_prim_if_exists(self.stage, GRIPPER_ROOT)
        UsdGeom.Xform.Define(self.stage, GRIPPER_ROOT)
        link6 = usd.world_transform(self.stage, self.link6_path)
        pad = phys.make_physics_material(self.stage, f'{GRIPPER_ROOT}/PadMaterial', *PAD_FRICTION, restitution=0.0)
        px, py, pz = g.palm_size_m
        palm = UsdGeom.Xform.Define(self.stage, f'{GRIPPER_ROOT}/Palm').GetPrim()
        usd.set_matrix_pose(palm, link6)
        body = usd.define_shape(self.stage, f'{GRIPPER_ROOT}/Palm/Body', 'cube', (px, py, pz), (0, 0, pz / 2),
                                (0.85, 0.86, 0.88))
        phys.add_collision(body.GetPrim())
        phys.make_rigid_body(palm, g.palm_mass_kg)
        phys.create_fixed_joint(self.stage, f'{GRIPPER_ROOT}/MountJoint', self.link6_path, str(palm.GetPath()),
                                np.eye(4))
        thick, width, length = g.finger_m
        lip_x, lip_h = g.lip_m
        self.finger_joints, self.finger_paths = [], []
        for name, side in (('FingerL', 1.0), ('FingerR', -1.0)):
            finger = UsdGeom.Xform.Define(self.stage, f'{GRIPPER_ROOT}/{name}').GetPrim()
            usd.set_matrix_pose(finger, link6 @ make_pose((side * g.open_m / 2, 0.0, pz)))
            for part, size, center in (('Pad', (thick, width, length), (side * thick / 2, 0, length / 2)),
                                       ('Lip', (lip_x, width, lip_h), (-side * lip_x / 2, 0, length - lip_h / 2))):
                geom = usd.define_shape(self.stage, f'{GRIPPER_ROOT}/{name}/{part}', 'cube', size, center,
                                        (0.12, 0.12, 0.13))
                phys.add_collision(geom.GetPrim())
            phys.make_rigid_body(finger, g.finger_mass_kg)
            phys.bind_physics_material(finger, pad)
            PhysxSchema.PhysxRigidBodyAPI.Apply(finger).CreateSolverPositionIterationCountAttr(32)
            joint = UsdPhysics.PrismaticJoint.Define(self.stage, f'{GRIPPER_ROOT}/{name}Joint')
            joint.CreateAxisAttr('X')
            joint.CreateBody0Rel().SetTargets([str(palm.GetPath())])
            joint.CreateBody1Rel().SetTargets([str(finger.GetPath())])
            joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(pz)))
            joint.CreateLocalRot0Attr(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            joint.CreateLocalRot1Attr(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
            limits = sorted((0.0, side * g.stroke_m / 2))
            joint.CreateLowerLimitAttr(float(limits[0]))
            joint.CreateUpperLimitAttr(float(limits[1]))
            joint.CreateExcludeFromArticulationAttr(True)
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), 'linear')
            drive.CreateTypeAttr('force')
            drive.CreateStiffnessAttr(FINGER_STIFFNESS_N_PER_M)
            drive.CreateDampingAttr(FINGER_DAMPING_N_S_PER_M)
            drive.CreateMaxForceAttr(float(g.grip_force_n))
            drive.CreateTargetPositionAttr(float(side * g.open_m / 2))
            self.finger_joints.append((joint.GetPrim(), side))
            self.finger_paths.append(str(finger.GetPath()))
        self.palm_path = str(palm.GetPath())
        for path in [self.palm_path] + self.finger_paths:     # 붙어 있는 link_6·숨긴 손과는 부딪히지 않게
            phys.filter_collisions(self.stage.GetPrimAtPath(path), [self.link6_path] + self.hand_paths)
        print(f'[밸브테스트] 그리퍼 달기: RG2 규격 (최대 {g.grip_force_n:.0f} N, 벌림 {g.open_m * 1000:.0f} mm), '
              f'TCP link_6 z {pz + length - TCP_FROM_FINGER_TIP_M:.3f} m')

    def _prepare_base_joints(self, model) -> None:
        self.base_joints = prepare_base_joints(model, '밸브테스트')

    def _drive(self):
        """몸체를 정지점까지 똑바로 옮긴다. dummy x·y 관절이 있으면 그 목표를, 없으면 몸체 자세를 직접 바꾼다."""
        if {'x', 'y'} <= set(getattr(self, 'base_idx', {})):
            yield from self._drive_joints()
        else:
            yield from self._drive_pose()
        yield from self._wait(SETTLE_AFTER_DRIVE_SEC)
        error = float(np.linalg.norm(self._body_world(self.base_path)[:2, 3] - self.stop_xy))
        print(f'[밸브테스트] 정지점 도착 (오차 {error * 100:.1f} cm)')
        if error > 0.05:
            raise StepFailed(f'정지점에서 {error * 100:.0f} cm 벗어남 (몸체가 밀리거나 미끄러짐)')

    def _drive_joints(self):
        """몸체 dummy x·y 관절 목표를 부드럽게 옮긴다 (관절 축은 그 관절의 body0 프레임 기준 x·y)."""
        from pxr import UsdPhysics
        joint = articulation_utils.find_joints(self.stage.GetPrimAtPath(self.robot_path),
                                               [self.base_joints['x']])[self.base_joints['x']]
        body0 = UsdPhysics.Joint(joint).GetBody0Rel().GetTargets()
        frame = self._body_world(str(body0[0])) if body0 else np.eye(4)
        rot0 = articulation_utils.joint_frames(joint)['rot0_wxyz']
        rot = frame[:3, :3] @ make_pose_wxyz((0.0, 0.0, 0.0), rot0)[:3, :3]
        base = self._body_world(self.base_path)
        delta_local = rot.T @ np.append(self.stop_xy - base[:2, 3], 0.0)
        indices = np.array([self.base_idx['x'], self.base_idx['y']])
        start = self._positions()[indices]
        duration = max(float(np.linalg.norm(delta_local[:2])) / DRIVE_SPEED_MPS, 0.1)
        elapsed = 0.0
        while elapsed < duration:
            elapsed += self.dt
            self._command(start + delta_local[:2] * _smoothstep(elapsed / duration), indices)
            yield

    def _drive_pose(self):
        starts = [tuple(np.asarray(v, float) for v in art.get_world_pose()) for art in self.movers]
        base = self._body_world(self.base_path)
        delta = np.append(self.stop_xy - base[:2, 3], 0.0)
        duration = max(float(np.linalg.norm(delta)) / DRIVE_SPEED_MPS, 0.1)
        elapsed = 0.0
        while elapsed < duration:
            elapsed += self.dt
            step = delta * _smoothstep(elapsed / duration)
            for art, (position, orientation) in zip(self.movers, starts):   # 몸체·팔 root 를 같이 옮긴다
                art.set_world_pose(position=position + step, orientation=orientation)
                if hasattr(art, 'set_linear_velocity'):
                    art.set_linear_velocity(np.zeros(3))
                    art.set_angular_velocity(np.zeros(3))
            yield

    # ── 끝 ──
    def _print_summary(self) -> None:
        print('[밸브테스트] ── 결과 ──')
        for type_name, ok, message in self.results:
            print(f'[밸브테스트]  {"성공" if ok else "실패"}  {type_name:<10} {message}')

    def stop(self) -> None:
        """사이클을 멈추고 팔을 지금 자세에 세운다 (만든 밸브는 남는다)."""
        self.loop.stop()
        self._hold()
        print('[밸브테스트] 멈춤')


def start(types=None) -> ValveTestDemo:
    """밸브 종류(기본: ibc_outlet, ibc_top, pipe)를 차례로 시험한다 (로봇이 있는 스테이지가 열려 있어야 함)."""
    return ValveTestDemo(types)


def setup_test_stage(robot_usd=None) -> str:
    """
    새 빈 스테이지에 물리 장면 + 바닥(위면 z=0) + 빛 + 로봇(원점, +x 를 봄)을 만든다. 반환: 로봇 prim 경로.

    robot_usd: 로봇 USD 경로 (기본: 저장소 isaac_sim/assets/Collected_main_robot/main_robot.usd). 지금 열린 씬은 닫힌다.
    """
    import omni.usd
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics
    robot_file = Path(robot_usd) if robot_usd else DEFAULT_ROBOT_USD
    if not robot_file.is_file():
        raise RuntimeError(f'로봇 USD 가 없습니다: {robot_file} (assets/solvent-facility-v3 브랜치를 받거나 경로를 넘기세요)')
    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())
    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr(9.81)
    ground = usd.define_shape(stage, '/World/Ground', 'cube', (GROUND_SIZE_M, GROUND_SIZE_M, 0.1),
                              center_m=(0.0, 0.0, -0.05), color_rgb=(0.35, 0.35, 0.35))
    phys.add_collision(ground.GetPrim())
    UsdLux.DistantLight.Define(stage, '/World/Light').CreateIntensityAttr(3000.0)
    robot = stage.DefinePrim(TEST_ROBOT_PRIM, 'Xform')
    robot.GetReferences().AddReference(str(robot_file))
    print(f'[밸브테스트] 시험 스테이지 준비: 바닥 + 로봇 {robot_file.name} → {TEST_ROBOT_PRIM}')
    return TEST_ROBOT_PRIM


def run_all(robot_usd=None, types=None) -> ValveTestDemo:
    """
    한 번에: 새 시험 스테이지를 만들고 밸브 3종(ibc_outlet → ibc_top → pipe)을 차례로 시험한다.

    지금 열린 씬은 저장하지 않고 닫히므로, 고친 게 있으면 먼저 저장한다.
    """
    setup_test_stage(robot_usd)
    return start(types)
