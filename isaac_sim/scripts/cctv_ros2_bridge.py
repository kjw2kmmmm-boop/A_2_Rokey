"""
Isaac Sim 씬의 CCTV 4대를 ROS 2 토픽으로 내보낸다 (Isaac Sim 5.x, isaacsim.ros2.bridge).

실행 (씬 solvent_warehouse.usda 를 연 상태에서)
    Window → Script Editor → 이 파일 열기 → Run   (Play 전/후 상관없음, 다시 실행해도 됨)
    그다음 ▶ Play 를 눌러야 영상이 나간다.

내보내는 토픽 (src/solvent/config/leak_detector.yaml 의 cameras.<id>.topic 과 같아야 한다)
    /cctv/nw/image_raw  ← /World/CCTV/CCTV_NW/Camera  (북서, 감지 노드 cctv1)
    /cctv/ne/image_raw  ← /World/CCTV/CCTV_NE/Camera  (북동, cctv2)
    /cctv/sw/image_raw  ← /World/CCTV/CCTV_SW/Camera  (남서, cctv3)
    /cctv/se/image_raw  ← /World/CCTV/CCTV_SE/Camera  (남동, cctv4)
    /cctv/<위치>/camera_info
    /clock             시뮬레이션 시간 (씬에 이미 /clock 발행 노드가 있으면 만들지 않음)

주의
    - 씬이 이미 위 토픽을 발행하고 있으면(ros2 topic list 로 확인) 이 스크립트는 실행하지 않는다.
      같은 카메라를 두 번 보내게 된다.
    - ROS_DOMAIN_ID 는 Isaac 을 띄운 터미널의 환경변수를 따른다. 감지 노드 쪽과 같아야 한다.
    - 이 스크립트는 씬에 그래프(/World/ROS2_CCTV)를 추가만 한다. 팀원이 만든 씬 파일을
      덮어쓰지 않도록 저장(Ctrl+S)하지 말거나, 다른 이름으로 저장한다.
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

from isaac_common import ros2_bridge, usd_utils  # noqa: E402,I100
from isaac_common.camera_utils import find_cameras  # noqa: E402,I100

GRAPH_PATH = '/World/ROS2_CCTV'

# 토픽 이름 앞부분 : 카메라 prim 경로 (씬의 CCTV_NW/NE/SW/SE 아래 Camera)
CCTV_CAMERAS = {
    'cctv/nw': '/World/CCTV/CCTV_NW/Camera',
    'cctv/ne': '/World/CCTV/CCTV_NE/Camera',
    'cctv/sw': '/World/CCTV/CCTV_SW/Camera',
    'cctv/se': '/World/CCTV/CCTV_SE/Camera',
}
# 씬 카메라의 aperture 가 36 x 20.25 (16:9) 라서 같은 비율로 맞춘다. 1280x720 은 카메라 4대 렌더링이 무거워
# Isaac 이 16~20 FPS 로 떨어져 640x360 으로 되돌렸다 (2026-12-17). 바꾸면 leak_detector.yaml 의 *_px 도 맞춘다
IMAGE_WIDTH_PX = 640
IMAGE_HEIGHT_PX = 360
# N 프레임 건너뛰고 한 번 보낸다. 통합 실행은 한 프레임이 1/60 초(시뮬레이션 시간)라 14 → 카메라당 4 Hz.
# 보내는 횟수만 줄 뿐 카메라는 매 프레임 렌더링한다. 감지 노드는 그중 카메라당 2 Hz 로 분석한다.
# 4대 x 640x360 4 Hz 는 약 88 Mbps. Isaac 이 60 FPS 보다 느리면 실제 시간으로는 그만큼 덜 온다 (20 FPS 면 1.3 Hz).
FRAME_SKIP_COUNT = 14


def graph_edits(cameras: dict, width_px: int, height_px: int, frame_skip_count: int,
                publish_clock: bool) -> dict:
    """
    og.Controller.edit 에 넘길 생성/연결/값 목록을 만든다 (Isaac 없이도 검사할 수 있게 순수 함수로 분리).

    cameras: {'cctv/nw': '/World/.../Camera', ...}
    반환: {'create': [(이름, 타입)], 'connect': [(출력, 입력)], 'values': [(입력, 값)]}
          카메라 prim 값은 문자열이며, 적용할 때 Sdf.Path 로 바꾼다.
    """
    edits = ros2_bridge.add_camera_publishers(ros2_bridge.base_edits(), cameras, width_px, height_px,
                                              frame_skip_count)
    return ros2_bridge.add_clock_publisher(edits) if publish_clock else edits


def setup_cctv_ros2_bridge() -> None:
    """씬의 CCTV 4대를 ROS 2 로 내보내는 그래프를 만든다 (이미 있으면 지우고 다시 만든다)."""
    from pxr import UsdGeom

    ros2_bridge.enable_extension()
    stage = usd_utils.get_stage()

    missing = [path for path in CCTV_CAMERAS.values()
               if not stage.GetPrimAtPath(path).IsA(UsdGeom.Camera)]
    if missing:
        raise RuntimeError(f'CCTV 카메라를 찾지 못했습니다: {missing}\n'
                           f'씬에 있는 카메라: {find_cameras(stage)}\n'
                           '→ 이 파일의 CCTV_CAMERAS 경로를 고치세요')

    publish_clock = not ros2_bridge.clock_already_published(stage, skip_path_prefix=GRAPH_PATH)
    edits = graph_edits(CCTV_CAMERAS, IMAGE_WIDTH_PX, IMAGE_HEIGHT_PX, FRAME_SKIP_COUNT, publish_clock)
    ros2_bridge.apply_graph_edits(stage, GRAPH_PATH, edits)   # 다시 실행해도 그래프가 두 개 생기지 않게
    for topic_id, camera_path in CCTV_CAMERAS.items():
        print(f'[cctv_ros2_bridge] /{topic_id}/image_raw ← {camera_path}')
    print(f'[cctv_ros2_bridge] /clock: {"발행" if publish_clock else "씬에 이미 있음 → 건너뜀"}')
    print('[cctv_ros2_bridge] ▶ Play 를 누르면 영상이 나갑니다. '
          '확인: ros2 topic hz /cctv/nw/image_raw')


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, Isaac 안이면 바로 실행한다
if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    setup_cctv_ros2_bridge()
