"""
Isaac Sim VS Code Edition 원격 실행(Run Remotely) 전용 런처 (a2_merge 기준).

GPU PC 에는 빈 Isaac Sim 만 켜 두고, 내 PC VS Code 에서 이 파일 하나만 열어
[Isaac Sim: Run Remotely] 로 실행하면 아래 순서가 한 번에 진행됩니다.
  1. 현재 스테이지에 /ridgeback 이 없으면 GPU PC 에서 ridgeback_m0609_navigation.usda 자동 오픈
  2. 해당 저장소의 isaac_sim/scripts 경로를 자동 등록
  3. cctv_ros2_bridge + leak_scenario + leak_clean_bridge 시작
  4. 타임라인 ▶ Play 자동 시작 (/odom, /clock, CCTV 영상 발행)

실행 후 내 PC 터미널:
  cd /home/asus/a2_merge
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  ros2 launch solvent leak_response_isaac.launch.py
"""
import importlib
import math
import os
from pathlib import Path
import sys

SCENE_FILENAME = 'ridgeback_m0609_navigation.usda'
ROBOT_PRIM_PATH = '/ridgeback'
# amr_control.yaml home_joints_rad / leak_clean_bridge.py HOME_Q 와 동일
HOME_JOINTS_RAD = (0.0, -1.571, 2.007, 0.0, 1.309, 0.0)
KNOWN_RELATIVE_DIRS = (
    'a2_merge/isaac_sim/scenes',
    'project3/A_2_Rokey/isaac_sim/scenes',
    'A_2_Rokey/isaac_sim/scenes',
    'ros2_ws/src/A_2_Rokey/isaac_sim/scenes',
    'isaac_sim/scenes',
)


def _find_scene_on_host() -> Path:
    """GPU PC 에서 ridgeback_m0609_navigation.usda 를 찾는다."""
    env_path = os.environ.get('ISAAC_SCENE_USD', '').strip()
    if env_path:
        p = Path(env_path).expanduser()
        if p.is_file():
            return p
        raise FileNotFoundError(f'ISAAC_SCENE_USD 에 파일이 없습니다: {p}')

    home = Path.home()
    for rel in KNOWN_RELATIVE_DIRS:
        candidate = home / rel / SCENE_FILENAME
        if candidate.is_file():
            return candidate

    skip = {'.git', '.cache', '.local', '.nv', '.vscode', 'build', 'install', 'log', 'node_modules'}
    for root, dirs, files in os.walk(home):
        rel_parts = Path(root).relative_to(home).parts
        dirs[:] = [] if len(rel_parts) >= 4 else [d for d in dirs if d not in skip and not d.startswith('.')]
        if SCENE_FILENAME in files:
            return Path(root) / SCENE_FILENAME

    raise FileNotFoundError(
        f'GPU PC({home})에서 {SCENE_FILENAME} 를 찾지 못했습니다.\n'
        'ISAAC_SCENE_USD 환경변수에 씬 경로를 지정하거나 Isaac Sim 에서 씬을 먼저 열어 주세요.'
    )


def _ensure_scene() -> Path:
    """현재 스테이지에 /ridgeback 이 없으면 씬을 열고, 해당 저장소의 scripts 경로를 반환한다."""
    import omni.kit.app
    import omni.timeline
    import omni.usd

    scene_path = _find_scene_on_host()
    scripts_dir = scene_path.parents[1] / 'scripts'
    contam_dir = scene_path.parents[1] / 'assets' / 'contamination'

    ctx = omni.usd.get_context()
    timeline = omni.timeline.get_timeline_interface()
    if timeline.is_playing():
        timeline.stop()
    print(f'[run_remote_a2_merge] 씬 열기: {scene_path}')
    if not ctx.open_stage(str(scene_path)):
        raise RuntimeError(f'씬 열기 실패: {scene_path}')

    os.environ['ISAAC_SCRIPTS_DIR'] = str(scripts_dir)
    for folder in (str(scripts_dir), str(contam_dir)):
        if Path(folder).is_dir():
            if folder in sys.path:
                sys.path.remove(folder)
            sys.path.insert(0, folder)
    return scripts_dir


def _set_arm_home_pose() -> None:
    """스폰 시점부터 팔 관절이 기본 홈 자세(HOME_JOINTS_RAD)를 유지하도록 초기각·드라이브 목표를 설정한다."""
    import omni.usd
    from pxr import Usd, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    robot = stage.GetPrimAtPath(ROBOT_PRIM_PATH)
    if not robot.IsValid():
        return
    targets = {f'joint_{i + 1}': math.degrees(rad) for i, rad in enumerate(HOME_JOINTS_RAD)}
    applied = 0
    for prim in Usd.PrimRange(robot):
        name = prim.GetName()
        if name not in targets or not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        deg = targets[name]
        drive = UsdPhysics.DriveAPI.Get(prim, 'angular') or UsdPhysics.DriveAPI.Apply(prim, 'angular')
        drive.CreateTargetPositionAttr().Set(deg)
        state_attr = prim.GetAttribute('state:angular:physics:position')
        if state_attr.IsValid():
            state_attr.Set(deg)
        applied += 1
    print(f'[run_remote_a2_merge] 팔 기본 자세 적용 완료 ({applied}/6 관절)')


def _cleanup_legacy_tools() -> None:
    """옛날 청소 데모/가짜 도구 prim 이 남아 있으면 제거한다 (/World/wet_extractor, /World/mop 은 유지)."""
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    for path in ('/World/LeakScenario/Tool', '/World/CleanDemo', '/World/TwoToolClean'):
        prim = stage.GetPrimAtPath(path)
        if prim.IsValid():
            stage.RemovePrim(path)


def run_all() -> None:
    """씬 오픈 + 팔 기본 자세 + CCTV/누출/물리청소 브리지 + Play 를 한 번에 실행한다."""
    import omni.timeline

    scripts_dir = _ensure_scene()
    _set_arm_home_pose()
    managed = ('cctv_ros2_bridge', 'leak_scenario', 'leak_clean_bridge', 'two_tool_clean', 'spill_live')
    for mod_name in list(sys.modules):
        if mod_name in managed or mod_name.startswith('isaac_common'):
            sys.modules.pop(mod_name, None)

    domain = os.environ.get('ROS_DOMAIN_ID', '0 (기본값)')
    print(f'[run_remote_a2_merge] 스크립트 경로: {scripts_dir} | ROS_DOMAIN_ID={domain}')

    for mod_name, fn_name in (
        ('cctv_ros2_bridge', 'setup_cctv_ros2_bridge'),
        ('leak_scenario', 'start'),
        ('leak_clean_bridge', 'start'),
    ):
        mod = importlib.import_module(mod_name)
        if 'omni.kit.app' not in sys.modules:
            getattr(mod, fn_name)()

    _cleanup_legacy_tools()
    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_playing():
        timeline.play()
    print('[run_remote_a2_merge] 준비 및 Play 완료! 내 PC 터미널에서 '
          'ros2 launch solvent leak_response_isaac.launch.py 를 실행하세요.')


if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    run_all()
