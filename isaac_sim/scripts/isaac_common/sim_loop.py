"""
Script Editor 에서 매 프레임 코드를 돌리는 헬퍼 (Isaac Sim 5.x, Kit update 이벤트).

데모·에셋 스크립트마다 '재생 확인 → update 구독 → 스테이지 바뀌면 해제' 를 따로 짜지 않게 모았다.
SimulationApp 을 쓰는 standalone 스크립트는 자기 루프(world.step)를 쓰고, 이건 Script Editor 용이다.
"""
from typing import Callable


def ensure_playing():
    """타임라인이 멈춰 있으면 ▶ Play 를 누른다. 반환: 타임라인 인터페이스."""
    import omni.timeline
    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_playing():
        timeline.play()
    return timeline


class UpdateLoop:
    """
    매 프레임 callback(dt_sec) 를 부른다.

    - only_while_playing=True: 일시정지 중엔 부르지 않는다 (경로 시간 등이 같이 멈추게)
    - 처음 시작한 스테이지가 닫히거나 다른 씬을 열면 스스로 멈춘다 (지난 씬 prim 을 건드리지 않게)
    - callback 에서 예외가 나면 로그를 남기고 멈춘다 (매 프레임 같은 에러가 쏟아지지 않게)
    - max_dt_sec: 끊겼다 돌아온 프레임의 큰 dt 를 이 값으로 자른다
    """

    def __init__(self, callback: Callable[[float], None], name: str,
                 only_while_playing: bool = True, max_dt_sec: float = 0.1,
                 default_dt_sec: float = 1.0 / 60.0):
        """callback(dt_sec) 와 구독 이름(로그·디버그용)을 받는다. start() 를 불러야 돈다."""
        self.callback = callback
        self.name = name
        self.only_while_playing = only_while_playing
        self.max_dt_sec = max_dt_sec
        self.default_dt_sec = default_dt_sec
        self._subscription = None
        self._stage = None
        self._timeline = None

    @property
    def running(self) -> bool:
        """구독 중인지."""
        return self._subscription is not None

    def start(self) -> 'UpdateLoop':
        """구독을 시작한다 (이미 돌고 있으면 그대로)."""
        import omni.kit.app
        import omni.timeline
        import omni.usd
        if self.running:
            return self
        self._stage = omni.usd.get_context().get_stage()
        self._timeline = omni.timeline.get_timeline_interface()
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._subscription = stream.create_subscription_to_pop(self._on_update, name=self.name)
        return self

    def stop(self) -> None:
        """구독을 끊는다."""
        self._subscription = None

    def _on_update(self, event) -> None:
        import omni.usd
        if omni.usd.get_context().get_stage() is not self._stage:
            print(f'[{self.name}] 스테이지가 바뀌어 멈춤')
            self.stop()
            return
        if self.only_while_playing and not self._timeline.is_playing():
            return
        payload = getattr(event, 'payload', None) or {}
        dt = min(float(payload.get('dt', self.default_dt_sec)), self.max_dt_sec)
        try:
            self.callback(dt)
        except Exception as error:  # noqa: B902 - 어떤 예외든 루프를 멈추고 알린다
            print(f'[{self.name}] 매 프레임 처리 중 오류로 멈춤: {type(error).__name__}: {error}')
            self.stop()
            raise
