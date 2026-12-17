"""
불량이 있는 IBC 탱크 에셋(usda)을 만든다. Isaac 없이 일반 Python 으로 실행한다.

    python3 isaac_sim/assets/solvent_facility/assets/ibc/build_ibc_defects.py

결과 (defects/ 폴더. ibc_pallet_preview.usda 를 참조하므로 원본은 그대로다)
    ibc_stain.usda      주입 중 튄 검은 액체 (윗면 + 앞면)
    ibc_yellowing.usda  노후 황변 (앞면 + 윗면)
    ibc_dent.usda       가벼운 파손 (앞면)
    ibc_all.usda        세 가지 모두

학습 사진(ibc_defect_cctv_synth.py)과 만드는 방법은 같고 난수만 다르다. 학습에 없던 모양이라 모델 확인용으로 쓴다.
"""
from pathlib import Path
import sys

import numpy as np

IBC_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(IBC_DIR.parents[3] / 'scripts'))
from isaac_common import ibc_cctv_defects as cctv  # noqa: E402,I100
from isaac_common.ibc_defect_math import parse_usda_inner_bottle  # noqa: E402

TANK = '/Items/ibc_tank'
_HIDE_BOTTLE = """
        over "InnerBottle"
        {
            token visibility = "invisible"
        }
"""
# 파일 이름: [(만드는 함수, 면, 난수 시드)]
# 파손은 무작위 모양 중 중간 크기(ibc_dent)와 조금 큰 것(ibc_all)을 골랐다
VARIANTS = {
    'ibc_stain': [(cctv.make_splash, '+z', 911), (cctv.make_splash, '-y', 912)],
    'ibc_yellowing': [(cctv.make_yellowing, '-y', 921), (cctv.make_yellowing, '+z', 922)],
    'ibc_dent': [(cctv.make_dent, '-y', 1053)],
    'ibc_all': [(cctv.make_splash, '+z', 941), (cctv.make_yellowing, '+x', 942),
                (cctv.make_dent, '-y', 957)],
}


def build_defects(name: str) -> list:
    """에셋 하나에 들어갈 불량 목록. 같은 이름이면 항상 같은 모양이다."""
    return [make(face, np.random.default_rng(seed)) for make, face, seed in VARIANTS[name]]


def _vectors(values: np.ndarray) -> str:
    return ', '.join('({:.5f}, {:.5f}, {:.5f})'.format(*row) for row in values)


def _numbers(values: list) -> str:
    return ', '.join(map(str, values))


def _mesh_text(name: str, part) -> str:
    material = f'{TANK}/Looks/IBCWhite' if part.rgb is None else f'{TANK}/{name}_Material'
    normals = '' if part.normals is None else (
        f'            normal3f[] normals = [{_vectors(part.normals)}] (\n'
        '                interpolation = "vertex"\n            )\n')
    extent = np.stack([part.points.min(axis=0), part.points.max(axis=0)])
    text = f"""
        def Mesh "{name}" (
            prepend apiSchemas = ["MaterialBindingAPI"]
        )
        {{
            uniform bool doubleSided = 1
            float3[] extent = [{_vectors(extent)}]
            int[] faceVertexCounts = [{_numbers(part.counts)}]
            int[] faceVertexIndices = [{_numbers(part.indices)}]
            rel material:binding = <{material}>
{normals}            point3f[] points = [{_vectors(part.points)}]
            uniform token subdivisionScheme = "none"
        }}
"""
    if part.rgb is not None:
        text += f"""
        def Material "{name}_Material"
        {{
            token outputs:surface.connect = <{material}/Surface.outputs:surface>

            def Shader "Surface"
            {{
                uniform token info:id = "UsdPreviewSurface"
                color3f inputs:diffuseColor = ({', '.join(map(str, part.rgb))})
                float inputs:roughness = {part.roughness:.4f}
                token outputs:surface
            }}
        }}
"""
    return text


def asset_text(name: str) -> str:
    """불량 탱크 에셋 하나의 usda 내용."""
    defects = build_defects(name)
    points, counts, indices = parse_usda_inner_bottle(str(IBC_DIR / 'assets' / 'ibc_tank.usda'))
    body = ''
    for number, defect in enumerate(defects):
        if defect.class_id == cctv.CLASS_DENT:      # 찌그러진 벽을 끼울 자리를 비운 통으로 바꾼다
            shell = cctv.bottle_without_wall(points, counts, indices, defect.face)
            body += _HIDE_BOTTLE + _mesh_text('Shell', shell)
        for layer, part in enumerate(defect.parts):
            body += _mesh_text(f'Defect_{number}_{layer}', part)
    return f"""#usda 1.0
(
    defaultPrim = "Items"
    doc = "build_ibc_defects.py 가 만든 파일. 직접 고치지 말고 다시 만든다"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Items" (
    prepend references = @../ibc_pallet_preview.usda@
)
{{
    over "ibc_tank"
    {{{body}    }}
}}
"""


def main() -> None:
    """에셋을 모두 만든다."""
    folder = IBC_DIR / 'defects'
    folder.mkdir(exist_ok=True)
    for name in VARIANTS:
        path = folder / f'{name}.usda'
        path.write_text(asset_text(name), encoding='utf-8')
        print(f'{path} ({path.stat().st_size / 1000:.0f} KB)')


if __name__ == '__main__':
    main()
