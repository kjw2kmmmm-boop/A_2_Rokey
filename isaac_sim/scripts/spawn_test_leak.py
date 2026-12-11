"""
누출 감지 테스트용: 탱크 옆 바닥에 갈색 웅덩이(얇은 원판)를 넣거나 뺀다 (Isaac Sim 5.x).

팀원의 누출(폐유) 에셋이 나오기 전까지 쓰는 임시 도구다.

실행
    Window → Script Editor → 이 파일 열기 → Run
    한 번 실행하면 생기고, 다시 실행하면 없어진다.

순서 (중요)
    1. ▶ Play, 감지 노드 실행 (ros2 launch solvent leak_detector.launch.py use_sim_time:=true)
    2. 노드 로그가 '누출=0 | cctv1=0 cctv2=0 ...' 로 바뀐 뒤에 이 스크립트 실행
       (노드는 시작 후 몇 초 동안 화면을 배경으로 기억한다. 그 전에 넣으면 배경으로 보고 못 잡는다)
    3. 몇 초 뒤 '누출=1' 과 '바닥 위치 추정 x=… y=… m' 로그 확인 → LEAK_CENTER_M 과 비교

주의: 씬 파일에 저장(Ctrl+S)하지 않는다. 테스트용 prim 이 팀원 씬 파일에 남는다.
"""

import os
import sys


def _add_isaac_scripts_to_path() -> None:
    """isaac_common 이 있는 isaac_sim/scripts 를 sys.path 에 넣는다 (Script Editor 는 __file__ 이 없을 수 있다)."""
    candidates = []
    try:
        candidates.append(os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    candidates += [os.environ.get('ISAAC_SCRIPTS_DIR', ''), os.getcwd(),
                   '~/project3/A_2_Rokey/isaac_sim/scripts', '~/A_2_Rokey/isaac_sim/scripts',
                   '~/clean_demo_scripts', '~/clean_demo']
    for folder in (os.path.expanduser(c) for c in candidates if c):
        if os.path.isfile(os.path.join(folder, 'isaac_common', '__init__.py')):
            if folder not in sys.path:
                sys.path.insert(0, folder)
            return
    raise RuntimeError('isaac_common 폴더를 찾지 못했습니다. ISAAC_SCRIPTS_DIR 환경변수에 '
                       'isaac_sim/scripts 경로를 넣거나 sys.path 에 직접 추가하세요')


_add_isaac_scripts_to_path()

from isaac_common import usd_utils  # noqa: E402,I100

LEAK_PRIM_PATH = '/World/TestLeak'
# 북쪽 1번 탱크(3.1, 6.0) 앞 바닥. 감지 노드의 탱크 둘레 감시 범위(ring_m 1.2) 안이다.
LEAK_CENTER_M = (3.25, 5.15)
LEAK_RADIUS_M = 0.35
LEAK_THICKNESS_M = 0.01
LEAK_COLOR_RGB = (0.30, 0.18, 0.07)  # 갈색 (폐유). 오프라인 검증에 쓴 색과 같다


def toggle_test_leak() -> bool:
    """테스트 누출이 없으면 만들고, 있으면 지운다. 반환: 지금 누출이 있으면 True."""
    from pxr import Gf, UsdGeom

    stage = usd_utils.get_stage()
    if usd_utils.remove_prim_if_exists(stage, LEAK_PRIM_PATH):
        print('[spawn_test_leak] 테스트 누출 제거')
        return False

    root = UsdGeom.Xform.Define(stage, LEAK_PRIM_PATH)
    root.AddTranslateOp().Set(Gf.Vec3d(LEAK_CENTER_M[0], LEAK_CENTER_M[1],
                                       LEAK_THICKNESS_M / 2.0))
    puddle = usd_utils.define_shape(stage, f'{LEAK_PRIM_PATH}/Puddle', 'cylinder',
                                    (LEAK_RADIUS_M, LEAK_THICKNESS_M))

    # 재질을 직접 붙인다: displayColor 만으로는 렌더러 설정에 따라 회색으로 보일 수 있다
    material = usd_utils.make_preview_material(stage, f'{LEAK_PRIM_PATH}/Material', LEAK_COLOR_RGB,
                                               roughness=0.3)
    usd_utils.bind_material(puddle.GetPrim(), material)

    print(f'[spawn_test_leak] 테스트 누출 생성: 중심 x={LEAK_CENTER_M[0]} y={LEAK_CENTER_M[1]} m, '
          f'반지름 {LEAK_RADIUS_M} m')
    return True


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, Isaac 안이면 바로 실행한다
if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    toggle_test_leak()
