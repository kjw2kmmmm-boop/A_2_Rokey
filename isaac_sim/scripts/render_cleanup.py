"""
로봇 에셋에 같이 저장돼 버린 안 쓰는 렌더 통로(RenderProduct)를 실행 중에만 끈다 (Isaac Sim 5.x).

ridgeback_m0609.usd 에 라이다용 9개·손목 카메라용 9개·깊이 2048x1080 1개가 저장돼 있다 (2026-12-17 Isaac 에서 확인).
스크립트를 여러 번 돌린 상태로 에셋을 저장하면서 들어간 것으로 보인다. 실제로 쓰는 통로는 실행할 때 새로 만든다.

끄는 것: 에셋 파일에만 있고(세션·임시 레이어에 없음) 어떤 OmniGraph 노드도 경로를 가리키지 않는 통로.
끄는 방법: 세션 레이어에서 active=False. 에셋 파일은 바꾸지 않고, 씬을 다시 열면 원래대로다.
되돌림: 켠 뒤 CHECK_AFTER_SEC 동안 그래프가 가리키는 통로가 하나라도 사라지면 끈 것을 모두 다시 켠다.
    직접 되돌리기: import builtins; builtins._render_cleanup.restore()
"""
import time
from typing import Iterable, List, Sequence, Tuple

CHECK_AFTER_SEC = 10.0          # 실제 시간. 이만큼 지켜본 뒤 감시를 끝낸다
RENDER_PRODUCT = 'RenderProduct'


def unused_products(products: Iterable[Tuple[str, Sequence[str]]], referenced: Iterable[str]) -> List[str]:
    """
    끌 통로 경로들.

    products: (경로, 그 prim 을 정의한 레이어 이름들). 레이어 이름이 'anon:' 이거나 세션 레이어면 이번 실행에서 만든 것.
    referenced: OmniGraph 노드 입력 값에 들어 있는 경로들.
    """
    used = set(referenced)
    return [path for path, layers in products
            if path not in used and layers and not any(_runtime_layer(name) for name in layers)]


def _runtime_layer(name: str) -> bool:
    return name.startswith('anon:') or name.endswith('session.usda')


def _graph_paths() -> set:
    """모든 그래프 노드의 문자열·토큰·경로 입력 값 중 '/' 로 시작하는 것."""
    import omni.graph.core as og
    found = set()
    for graph in og.get_all_graphs():
        for node in graph.get_nodes():
            for attribute in node.get_attributes():
                try:
                    value = attribute.get()
                except Exception:          # 읽을 수 없는 형식(번들 등)은 경로가 아니다
                    continue
                for item in (value if isinstance(value, (list, tuple)) else [value]):
                    text = str(item)
                    if text.startswith('/'):
                        found.add(text)
    return found


class RenderCleanup:
    """끈 통로를 기억하고, 쓰던 통로가 사라지면 되돌린다."""

    def __init__(self, stage):
        """stage: 지금 열린 USD 스테이지."""
        self.stage, self.disabled, self.loop = stage, [], None

    def run(self) -> str:
        """안 쓰는 통로를 끄고 결과 한 줄을 돌려준다."""
        from pxr import Usd
        products = [(str(prim.GetPath()), [spec.layer.identifier for spec in prim.GetPrimStack()])
                    for prim in self.stage.Traverse() if prim.GetTypeName() == RENDER_PRODUCT]
        self.referenced = _graph_paths()
        self.disabled = unused_products(products, self.referenced)
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for path in self.disabled:
                self.stage.GetPrimAtPath(path).SetActive(False)
        for path in self.disabled:
            print(f'[렌더 정리] 끔: {path}')
        self._watch()
        return f'렌더 통로 {len(products)}개 중 안 쓰는 {len(self.disabled)}개 끔'

    def restore(self) -> None:
        """끈 통로를 모두 다시 켠다."""
        from pxr import Usd
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for path in self.disabled:
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    prim.SetActive(True)
        print(f'[렌더 정리] {len(self.disabled)}개 다시 켬')
        self.disabled = []

    def _watch(self) -> None:
        """그래프가 쓰는 통로가 사라지면 되돌린다. 재생 중 새로 만들어지는 통로도 다시 본다."""
        from isaac_common import sim_loop
        end = []                                   # 재생이 시작된 뒤부터 잰다

        def check(_dt: float) -> None:
            end[:] = end or [time.monotonic() + CHECK_AFTER_SEC]
            if not self.disabled or time.monotonic() > end[0]:
                self.loop.stop()
                return
            wanted = _graph_paths() & set(self.disabled)
            if wanted:
                print(f'[렌더 정리] ⚠ 그래프가 끈 통로를 씀: {sorted(wanted)}')
                self.restore()
                self.loop.stop()

        self.loop = sim_loop.UpdateLoop(check, 'render_cleanup').start()


def start(stage) -> str:
    """이전 것을 되돌리지 않고 새로 끈다 (씬을 새로 열었으므로). 결과 한 줄."""
    import builtins
    builtins._render_cleanup = RenderCleanup(stage)
    return builtins._render_cleanup.run()
