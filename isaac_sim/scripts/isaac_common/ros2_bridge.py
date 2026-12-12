"""
Isaac Sim 5.x ROS 2 Bridge (isaacsim.ros2.bridge) OmniGraph 헬퍼.

카메라 영상(CCTV·로봇 손목·지게차 카메라), /clock 처럼 씬 데이터를 ROS 토픽으로 내보내는 그래프를
스크립트마다 따로 짜지 않게 모았다. '무엇을 만들지'(edits) 를 순수 함수로 만들고, apply_graph_edits 로 적용한다.
→ edits 는 Isaac 없이도 테스트할 수 있다.

edits 형식: {'create': [(노드 이름, 노드 타입)], 'connect': [(출력, 입력)], 'values': [(입력, 값)]}
"""

ROS2_BRIDGE_EXTENSION = 'isaacsim.ros2.bridge'

# OmniGraph 노드 타입 (Isaac Sim 4.5~5.x 이름. 4.x 이전은 omni.isaac.*, 6.x 는 확장 이름이 isaacsim.ros2.nodes 로 바뀜)
NODE_ON_TICK = 'omni.graph.action.OnPlaybackTick'
NODE_RUN_ONCE = 'isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame'
NODE_RENDER_PRODUCT = 'isaacsim.core.nodes.IsaacCreateRenderProduct'
NODE_CAMERA_HELPER = 'isaacsim.ros2.bridge.ROS2CameraHelper'
NODE_CONTEXT = 'isaacsim.ros2.bridge.ROS2Context'
NODE_READ_SIM_TIME = 'isaacsim.core.nodes.IsaacReadSimulationTime'
NODE_PUBLISH_CLOCK = 'isaacsim.ros2.bridge.ROS2PublishClock'

# 값이 prim 경로(관계)인 입력: 적용할 때 Sdf.Path 목록으로 바꿔 넣는다
PATH_INPUT_SUFFIXES = ('inputs:cameraPrim', 'inputs:targetPrim', 'inputs:chassisPrim')


def base_edits() -> dict:
    """모든 ROS 그래프의 뼈대: 재생 틱 → 한 프레임 실행, ROS 2 컨텍스트."""
    return {
        'create': [('OnTick', NODE_ON_TICK), ('RunOnce', NODE_RUN_ONCE), ('Context', NODE_CONTEXT)],
        'connect': [('OnTick.outputs:tick', 'RunOnce.inputs:execIn')],
        'values': [],
    }


def add_camera_publishers(edits: dict, cameras: dict, width_px: int, height_px: int,
                          frame_skip_count: int) -> dict:
    """
    카메라마다 <토픽>/image_raw (rgb) 와 <토픽>/camera_info 발행 노드를 edits 에 더한다.

    cameras: {'cctv/nw': '/World/CCTV/CCTV_NW/Camera', 'rgb_wrist': '/ridgeback/.../Camera'}
             키가 토픽 앞부분이자 frame_id ('/' 는 '_' 로) 가 된다
    frame_skip_count: N 프레임 건너뛰고 한 번 보낸다 (네트워크 부하 조절)
    """
    for topic_id, camera_path in cameras.items():
        suffix = topic_id.replace('/', '_')   # 그래프 노드 이름에는 '/' 를 못 쓴다
        render, rgb, info = f'Render_{suffix}', f'Rgb_{suffix}', f'Info_{suffix}'
        edits['create'] += [(render, NODE_RENDER_PRODUCT), (rgb, NODE_CAMERA_HELPER),
                            (info, NODE_CAMERA_HELPER)]
        edits['connect'] += [
            ('RunOnce.outputs:step', f'{render}.inputs:execIn'),
            (f'{render}.outputs:execOut', f'{rgb}.inputs:execIn'),
            (f'{render}.outputs:renderProductPath', f'{rgb}.inputs:renderProductPath'),
            ('Context.outputs:context', f'{rgb}.inputs:context'),
            (f'{render}.outputs:execOut', f'{info}.inputs:execIn'),
            (f'{render}.outputs:renderProductPath', f'{info}.inputs:renderProductPath'),
            ('Context.outputs:context', f'{info}.inputs:context'),
        ]
        edits['values'] += [
            (f'{render}.inputs:cameraPrim', camera_path),
            (f'{render}.inputs:width', width_px),
            (f'{render}.inputs:height', height_px),
            (f'{rgb}.inputs:type', 'rgb'),
            (f'{rgb}.inputs:topicName', f'{topic_id}/image_raw'),
            (f'{rgb}.inputs:frameId', suffix),
            (f'{rgb}.inputs:frameSkipCount', frame_skip_count),
            (f'{info}.inputs:type', 'camera_info'),
            (f'{info}.inputs:topicName', f'{topic_id}/camera_info'),
            (f'{info}.inputs:frameId', suffix),
            (f'{info}.inputs:frameSkipCount', frame_skip_count),
        ]
    return edits


def add_clock_publisher(edits: dict) -> dict:
    """/clock (시뮬레이션 시간) 발행 노드를 edits 에 더한다. ROS 노드는 use_sim_time:=true 로 이 시간을 쓴다."""
    edits['create'] += [('ReadSimTime', NODE_READ_SIM_TIME), ('PublishClock', NODE_PUBLISH_CLOCK)]
    edits['connect'] += [
        ('OnTick.outputs:tick', 'PublishClock.inputs:execIn'),
        ('ReadSimTime.outputs:simulationTime', 'PublishClock.inputs:timeStamp'),
        ('Context.outputs:context', 'PublishClock.inputs:context'),
    ]
    return edits


def enable_extension(name: str = ROS2_BRIDGE_EXTENSION) -> None:
    """확장이 꺼져 있으면 켠다 (ROS 2 Bridge 노드 타입을 쓰기 전에 필요)."""
    import omni.kit.app
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled(name):
        manager.set_extension_enabled_immediate(name, True)


def clock_already_published(stage, skip_path_prefix: str = '') -> bool:
    """씬의 다른 그래프가 이미 /clock 을 보내는지 (두 번 보내면 시간이 튄다). skip_path_prefix 아래는 안 본다."""
    for prim in stage.Traverse():
        if skip_path_prefix and str(prim.GetPath()).startswith(skip_path_prefix):
            continue
        attr = prim.GetAttribute('node:type')
        if attr and attr.Get() == NODE_PUBLISH_CLOCK:
            return True
    return False


def apply_graph_edits(stage, graph_path: str, edits: dict, replace: bool = True) -> None:
    """
    실행 그래프(action graph)를 edits 대로 만든다.

    replace=True 면 같은 경로의 그래프를 지우고 다시 만든다 (스크립트를 다시 실행해도 두 개 생기지 않게).
    """
    import omni.graph.core as og
    from pxr import Sdf
    if replace and stage.GetPrimAtPath(graph_path):
        stage.RemovePrim(graph_path)
    values = [(key, [Sdf.Path(value)] if key.endswith(PATH_INPUT_SUFFIXES) else value)
              for key, value in edits['values']]
    keys = og.Controller.Keys
    og.Controller.edit(
        {'graph_path': graph_path, 'evaluator_name': 'execution'},
        {keys.CREATE_NODES: edits['create'], keys.CONNECT: edits['connect'], keys.SET_VALUES: values},
    )
