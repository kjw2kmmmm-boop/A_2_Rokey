"""
Standalone 실행 (python.sh 스크립트.py) 용 SimulationApp 시작 헬퍼. Isaac Sim 5.x.

⚠ 순서: SimulationApp 을 만들기 '전에는' omni.*, isaacsim.core.*, pxr 를 import 하면 안 된다.
   이 모듈은 맨 위에서 아무것도 import 하지 않으므로, 스크립트 첫 줄에서 불러도 안전하다.

    from isaac_common.app import start_simulation_app
    app = start_simulation_app(headless=True, extensions=['isaacsim.ros2.bridge'])
    from isaac_common import usd_utils          # ← SimulationApp 뒤에 import
    ...
    app.close()

Script Editor(이미 켜진 Isaac)에서는 이 모듈을 쓰지 않는다.
"""
from typing import Iterable, Optional


def start_simulation_app(headless: bool = True, extensions: Optional[Iterable[str]] = None,
                         **config):
    """
    Isaac 앱(SimulationApp)을 만들고 필요한 확장을 켠다. 반환: SimulationApp.

    config: SimulationApp 설정 (예: width=1280, height=720, renderer='RaytracedLighting')
    """
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': headless, **config})
    if extensions:
        import omni.kit.app
        manager = omni.kit.app.get_app().get_extension_manager()
        for name in extensions:
            manager.set_extension_enabled_immediate(name, True)
    return app


def open_stage(path: str, app=None) -> None:
    """USD 씬을 열고 로딩이 끝날 때까지 기다린다 (app 이 있으면 update 를 돌려 기다림)."""
    import omni.usd
    context = omni.usd.get_context()
    if not context.open_stage(path):
        raise RuntimeError(f'씬을 열지 못했습니다: {path}')
    if app is not None:
        from isaacsim.core.utils.stage import is_stage_loading
        while is_stage_loading():
            app.update()
