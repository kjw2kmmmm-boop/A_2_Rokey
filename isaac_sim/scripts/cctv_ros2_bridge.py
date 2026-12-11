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

import sys

# 노드 이름은 Isaac Sim 4.5~5.x 기준. 6.x 는 확장 이름이 isaacsim.ros2.nodes 로 바뀌었다.
ROS2_BRIDGE_EXTENSION = 'isaacsim.ros2.bridge'
NODE_ON_TICK = 'omni.graph.action.OnPlaybackTick'
NODE_RUN_ONCE = 'isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame'
NODE_RENDER_PRODUCT = 'isaacsim.core.nodes.IsaacCreateRenderProduct'
NODE_CAMERA_HELPER = 'isaacsim.ros2.bridge.ROS2CameraHelper'
NODE_CONTEXT = 'isaacsim.ros2.bridge.ROS2Context'
NODE_READ_SIM_TIME = 'isaacsim.core.nodes.IsaacReadSimulationTime'
NODE_PUBLISH_CLOCK = 'isaacsim.ros2.bridge.ROS2PublishClock'

GRAPH_PATH = '/World/ROS2_CCTV'

# 토픽 이름 앞부분 : 카메라 prim 경로 (씬의 CCTV_NW/NE/SW/SE 아래 Camera)
CCTV_CAMERAS = {
    'cctv/nw': '/World/CCTV/CCTV_NW/Camera',
    'cctv/ne': '/World/CCTV/CCTV_NE/Camera',
    'cctv/sw': '/World/CCTV/CCTV_SW/Camera',
    'cctv/se': '/World/CCTV/CCTV_SE/Camera',
}
# 씬 카메라의 aperture 가 36 x 20.25 (16:9) 라서 같은 비율로 맞춘다. 감지 노드 검증도 640x360 으로 했다.
IMAGE_WIDTH_PX = 640
IMAGE_HEIGHT_PX = 360
# N 프레임 건너뛰고 한 번 보낸다 (Isaac 30~60 FPS 기준 14 → 약 2~4 Hz).
# 감지 노드는 카메라당 2 Hz 로만 분석한다. 다른 PC 로 보낼 때 4대 x 640x360 영상이
# 10 Hz 면 약 220 Mbps 라 와이파이에서 끊긴다 → 2~4 Hz(약 45~90 Mbps)로 줄였다.
FRAME_SKIP_COUNT = 14


def graph_edits(cameras: dict, width_px: int, height_px: int, frame_skip_count: int,
                publish_clock: bool) -> dict:
    """
    og.Controller.edit 에 넘길 생성/연결/값 목록을 만든다 (Isaac 없이도 검사할 수 있게 순수 함수로 분리).

    cameras: {'cctv/nw': '/World/.../Camera', ...}
    반환: {'create': [(이름, 타입)], 'connect': [(출력, 입력)], 'values': [(입력, 값)]}
          카메라 prim 값은 문자열이며, 적용할 때 Sdf.Path 로 바꾼다.
    """
    create = [('OnTick', NODE_ON_TICK), ('RunOnce', NODE_RUN_ONCE), ('Context', NODE_CONTEXT)]
    connect = [('OnTick.outputs:tick', 'RunOnce.inputs:execIn')]
    values = []
    for topic_id, camera_path in cameras.items():
        node_suffix = topic_id.replace('/', '_')   # 그래프 노드 이름에는 '/' 를 못 쓴다
        frame_id = node_suffix
        render = f'Render_{node_suffix}'
        rgb = f'Rgb_{node_suffix}'
        info = f'Info_{node_suffix}'
        create += [(render, NODE_RENDER_PRODUCT), (rgb, NODE_CAMERA_HELPER),
                   (info, NODE_CAMERA_HELPER)]
        connect += [
            ('RunOnce.outputs:step', f'{render}.inputs:execIn'),
            (f'{render}.outputs:execOut', f'{rgb}.inputs:execIn'),
            (f'{render}.outputs:renderProductPath', f'{rgb}.inputs:renderProductPath'),
            ('Context.outputs:context', f'{rgb}.inputs:context'),
            (f'{render}.outputs:execOut', f'{info}.inputs:execIn'),
            (f'{render}.outputs:renderProductPath', f'{info}.inputs:renderProductPath'),
            ('Context.outputs:context', f'{info}.inputs:context'),
        ]
        values += [
            (f'{render}.inputs:cameraPrim', camera_path),
            (f'{render}.inputs:width', width_px),
            (f'{render}.inputs:height', height_px),
            (f'{rgb}.inputs:type', 'rgb'),
            (f'{rgb}.inputs:topicName', f'{topic_id}/image_raw'),
            (f'{rgb}.inputs:frameId', frame_id),
            (f'{rgb}.inputs:frameSkipCount', frame_skip_count),
            (f'{info}.inputs:type', 'camera_info'),
            (f'{info}.inputs:topicName', f'{topic_id}/camera_info'),
            (f'{info}.inputs:frameId', frame_id),
            (f'{info}.inputs:frameSkipCount', frame_skip_count),
        ]
    if publish_clock:
        create += [('ReadSimTime', NODE_READ_SIM_TIME), ('PublishClock', NODE_PUBLISH_CLOCK)]
        connect += [
            ('OnTick.outputs:tick', 'PublishClock.inputs:execIn'),
            ('ReadSimTime.outputs:simulationTime', 'PublishClock.inputs:timeStamp'),
            ('Context.outputs:context', 'PublishClock.inputs:context'),
        ]
    return {'create': create, 'connect': connect, 'values': values}


def _find_cameras(stage) -> list:
    from pxr import UsdGeom
    return [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]


def _clock_already_published(stage) -> bool:
    """씬의 다른 그래프가 이미 /clock 을 보내면 중복으로 만들지 않는다."""
    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith(GRAPH_PATH):
            continue
        attr = prim.GetAttribute('node:type')
        if attr and attr.Get() == NODE_PUBLISH_CLOCK:
            return True
    return False


def setup_cctv_ros2_bridge() -> None:
    """씬의 CCTV 4대를 ROS 2 로 내보내는 그래프를 만든다 (이미 있으면 지우고 다시 만든다)."""
    import omni.graph.core as og
    import omni.kit.app
    import omni.usd
    from pxr import Sdf, UsdGeom

    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled(ROS2_BRIDGE_EXTENSION):
        manager.set_extension_enabled_immediate(ROS2_BRIDGE_EXTENSION, True)

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError('열린 씬이 없습니다. solvent_warehouse.usda 를 먼저 여세요')

    missing = [path for path in CCTV_CAMERAS.values()
               if not stage.GetPrimAtPath(path).IsA(UsdGeom.Camera)]
    if missing:
        raise RuntimeError(f'CCTV 카메라를 찾지 못했습니다: {missing}\n'
                           f'씬에 있는 카메라: {_find_cameras(stage)}\n'
                           '→ 이 파일의 CCTV_CAMERAS 경로를 고치세요')

    if stage.GetPrimAtPath(GRAPH_PATH):
        stage.RemovePrim(GRAPH_PATH)  # 다시 실행해도 그래프가 두 개 생기지 않게

    publish_clock = not _clock_already_published(stage)
    edits = graph_edits(CCTV_CAMERAS, IMAGE_WIDTH_PX, IMAGE_HEIGHT_PX, FRAME_SKIP_COUNT,
                        publish_clock)
    values = [(key, [Sdf.Path(value)] if key.endswith('inputs:cameraPrim') else value)
              for key, value in edits['values']]
    keys = og.Controller.Keys
    og.Controller.edit(
        {'graph_path': GRAPH_PATH, 'evaluator_name': 'execution'},
        {keys.CREATE_NODES: edits['create'],
         keys.CONNECT: edits['connect'],
         keys.SET_VALUES: values},
    )
    for topic_id, camera_path in CCTV_CAMERAS.items():
        print(f'[cctv_ros2_bridge] /{topic_id}/image_raw ← {camera_path}')
    print(f'[cctv_ros2_bridge] /clock: {"발행" if publish_clock else "씬에 이미 있음 → 건너뜀"}')
    print('[cctv_ros2_bridge] ▶ Play 를 누르면 영상이 나갑니다. '
          '확인: ros2 topic hz /cctv/nw/image_raw')


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, Isaac 안이면 바로 실행한다
if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    setup_cctv_ros2_bridge()
