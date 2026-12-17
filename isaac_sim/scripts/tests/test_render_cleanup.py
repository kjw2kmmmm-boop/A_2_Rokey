"""render_cleanup 의 Isaac 없는 고르기 시험."""
from render_cleanup import unused_products

ASSET = '/home/rokey/leak_response_run/x/isaac_sim/assets/ridgeback_m0609/ridgeback_m0609.usd'
SCENE = '/home/rokey/leak_response_run/x/isaac_sim/scenes/ridgeback_m0609_navigation.usda'
HYDRA = '/Render/OmniverseKit/HydraTextures/'


def test_only_asset_only_and_unreferenced_products_are_disabled():
    """2026-12-17 Isaac 목록 일부: 에셋에만 있는 중복은 끄고, 이번 실행에서 만든 것은 둔다."""
    products = [
        (HYDRA + 'Replicator', [ASSET]),                               # 에셋에 저장된 라이다 중복
        (HYDRA + 'Replicator_03', [ASSET]),                            # 에셋에 저장된 손목 중복
        ('/ridgeback/x/Camera_Pseudo_Depth_render_product', [ASSET]),  # 에셋의 2048x1080 깊이
        (HYDRA + 'Replicator_18', ['anon:0x6431930d5540', SCENE]),     # 이번 실행의 CCTV
        (HYDRA + 'Replicator_22', ['anon:0x6431930d5540', SCENE]),     # 이번 실행의 라이다
        (HYDRA + 'omni_kit_widget_viewport_ViewportTexture_0', ['anon:0x1', SCENE]),
    ]
    assert unused_products(products, []) == [HYDRA + 'Replicator', HYDRA + 'Replicator_03',
                                             '/ridgeback/x/Camera_Pseudo_Depth_render_product']


def test_product_used_by_a_graph_is_kept():
    """ROS 그래프가 에셋의 통로를 가리키면 끄지 않는다 (끄면 /scan 이 끊긴다)."""
    products = [(HYDRA + 'Replicator', [ASSET]), (HYDRA + 'Replicator_01', [ASSET])]
    assert unused_products(products, [HYDRA + 'Replicator']) == [HYDRA + 'Replicator_01']


def test_session_layer_product_is_kept():
    """세션 레이어에 있거나 레이어를 모르는 통로는 끄지 않는다."""
    assert unused_products([('/Render/a', ['/tmp/stage-session.usda'])], []) == []
    assert unused_products([('/Render/b', [])], []) == []
