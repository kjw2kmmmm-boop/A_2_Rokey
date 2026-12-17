"""창고 v2 바닥 안전선(`assets/floor_markings_v2.usda`)을 만든다.

좌표는 `2D도면 V2.dxf`의 마지막 평면도(남서쪽 모서리 원점, mm)에서 옮겨 적었다.
- 안전선(도면층 `라인`): 칸 테두리, 통로 경계, 지게차 보관소 통로
- 중심선(도면층 `라인`): 주 통로, 칸, 보관소 통로 중심선. 노란 점선이다.
- 구역선(도면층 `0`): 정리 구역, 마스터 로봇 대기 구역, 지게차 보관소 경계와 표시
- IBC 자리선(도면층 `0`의 1.2 m x 1.0 m 상자): 흰색
- 선은 모두 광택 없는 재질(거칠기 1, 반사 0)로 칠한다.

표준 Python만 쓴다. 실행: `python3 build_floor_markings_v2.py`
"""

from pathlib import Path

OUTPUT = Path(__file__).resolve().parent / 'assets' / 'floor_markings_v2.usda'

# 사용자 요청: 안전선 높이 0.0005 m. 바닥 윗면(z=0) 위에 올린다.
LINE_THICKNESS_M = 0.0005
SAFETY_WIDTH_M = 0.05
CENTER_WIDTH_M = 0.03
DASH_M = 0.30
GAP_M = 0.20

YELLOW = (0.95, 0.67, 0.06)   # 기존 창고 안전선과 같은 노랑
ORANGE = (0.9, 0.56, 0.035)   # 기존 작업장 표시와 같은 주황
WHITE = (0.85, 0.87, 0.88)    # IBC 자리선

# (x0, y0, x1, y1) mm
SAFETY_LINES = [
    # 남쪽 칸 바닥선과 북쪽 칸 윗선
    *[(x0, 400, x0 + 1400, 400) for x0 in (2400, 4100, 5800, 7500, 10500)],
    *[(x0, 8600, x0 + 1400, 8600) for x0 in (2400, 4100, 5800, 7500, 10500)],
    # 칸 옆선
    *[(x, 400, x, 3800) for x in (2400, 3800, 4100, 5500, 5800, 7200, 7500, 8900, 10500)],
    *[(x, 5200, x, 8600) for x in (2400, 3800, 4100, 5500, 5800, 7200, 7500, 8900, 10500)],
    (11900, 400, 11900, 8600),
    # 주 통로 남쪽 경계(칸 사이 구간)
    (0, 3800, 2400, 3800), (3800, 3800, 4100, 3800), (5500, 3800, 5800, 3800),
    (7200, 3800, 7500, 3800), (8900, 3800, 10500, 3800),
    # 주 통로 북쪽 경계(지게차 보관소 통로 입구 제외)
    (0, 5200, 600, 5200), (2000, 5200, 2400, 5200), (3800, 5200, 4100, 5200),
    (5500, 5200, 5800, 5200), (7200, 5200, 7500, 5200), (8900, 5200, 10500, 5200),
    # 지게차 보관소 통로
    (600, 5200, 600, 6000), (2000, 5200, 2000, 6000),
]

# 지게차 중심선. 모두 점선이다.
CENTER_LINES = [
    (0, 4500, 11200, 4500),
    *[(x, 1500, x, 7500) for x in (3100, 4800, 6500, 8200, 11200)],
]
CORRIDOR_CENTER_LINES = [(1300, 4500, 1300, 6000)]

# IBC 자리(1.2 m x 1.0 m). 보관 8칸과 작업장 a, b.
IBC_FOOTPRINTS = [
    (x0, y0, x0 + 1200, y0 + 1000)
    for x0 in (2500, 4200, 5900, 7600, 10600) for y0 in (500, 7500)
]

# 지게차 보관소 경계와 바닥 그림(남쪽을 보는 지게차: 차체 상자 + 포크 2개).
FORKLIFT_PARKING_LINES = [
    (0, 6000, 600, 6000), (0, 6000, 0, 9000), (0, 9000, 2000, 9000),
    (2000, 6000, 2000, 9000),
    (650, 7300, 1350, 7300), (650, 8300, 1350, 8300),
    (650, 7300, 650, 8300), (1350, 7300, 1350, 8300),
    (800, 6600, 800, 7300), (1200, 6600, 1200, 7300),
]

ZONE_LINES = [
    # 정리 구역(남서)
    (0, 2000, 2000, 2000), (2000, 0, 2000, 2000),
    # 마스터 로봇 대기 구역(a 옆, b 옆)
    (12500, 7000, 14000, 7000), (12500, 7000, 12500, 9000),
    (12500, 2000, 14000, 2000), (12500, 0, 12500, 2000),
]


def _segments(line, dashed):
    x0, y0, x1, y1 = (v / 1000.0 for v in line)
    length = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
    if not dashed:
        return [(x0, y0, x1, y1)]
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    out, s = [], 0.0
    while s < length:
        e = min(s + DASH_M, length)
        out.append((x0 + ux * s, y0 + uy * s, x0 + ux * e, y0 + uy * e))
        s += DASH_M + GAP_M
    return out


MATERIALS = {'Yellow': YELLOW, 'Orange': ORANGE, 'White': WHITE}


def _material(name, color):
    # 반사(specular)를 0으로 두어 조명 아래에서도 번들거리지 않게 한다.
    return (
        f'        def Material "{name}"\n        {{\n'
        f'            token outputs:surface.connect = </FloorMarkings/Looks/{name}/Surface.outputs:surface>\n\n'
        f'            def Shader "Surface"\n            {{\n'
        '                uniform token info:id = "UsdPreviewSurface"\n'
        f'                color3f inputs:diffuseColor = ({color[0]}, {color[1]}, {color[2]})\n'
        '                float inputs:roughness = 1\n'
        '                int inputs:useSpecularWorkflow = 1\n'
        '                color3f inputs:specularColor = (0, 0, 0)\n'
        '                token outputs:surface\n'
        '            }\n        }\n'
    )


def _cube(name, seg, width, material):
    color = MATERIALS[material]
    x0, y0, x1, y1 = seg
    horizontal = abs(y1 - y0) < 1e-9
    length = abs(x1 - x0) if horizontal else abs(y1 - y0)
    # 선 끝이 모서리에서 겹치도록 길이에 선폭을 더한다.
    sx, sy = (length + width, width) if horizontal else (width, length + width)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    return (
        f'    def Cube "{name}" (\n        prepend apiSchemas = ["MaterialBindingAPI"]\n    )\n    {{\n'
        f'        rel material:binding = </FloorMarkings/Looks/{material}>\n'
        f'        color3f[] primvars:displayColor = [({color[0]}, {color[1]}, {color[2]})]\n'
        '        double size = 1\n'
        f'        float3 xformOp:scale = ({sx:.4f}, {sy:.4f}, {LINE_THICKNESS_M})\n'
        f'        double3 xformOp:translate = ({cx:.4f}, {cy:.4f}, {LINE_THICKNESS_M / 2})\n'
        '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]\n'
        '    }\n'
    )


def build() -> str:
    parts = [
        '#usda 1.0\n(\n    customLayerData = {\n'
        '        string description = "Warehouse v2 floor lines from 2D drawing V2 (14 m by 9 m). '
        'Generated by build_floor_markings_v2.py."\n    }\n'
        '    defaultPrim = "FloorMarkings"\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n\n'
        'def Xform "FloorMarkings"\n{\n    def Scope "Looks"\n    {\n'
    ]
    parts += [_material(name, color) for name, color in MATERIALS.items()]
    parts.append('    }\n\n')
    footprint_lines = []
    for x0, y0, x1, y1 in IBC_FOOTPRINTS:
        footprint_lines += [(x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1), (x1, y0, x1, y1)]
    groups = (('Safety', SAFETY_LINES, SAFETY_WIDTH_M, 'Yellow', False),
              ('Zone', ZONE_LINES, SAFETY_WIDTH_M, 'Orange', False),
              ('ForkliftParking', FORKLIFT_PARKING_LINES, SAFETY_WIDTH_M, 'Yellow', False),
              ('Center', CENTER_LINES, CENTER_WIDTH_M, 'Yellow', True),
              ('CorridorCenter', CORRIDOR_CENTER_LINES, CENTER_WIDTH_M, 'Yellow', True),
              ('IbcSpot', footprint_lines, SAFETY_WIDTH_M, 'White', False))
    for prefix, lines, width, color, dashed in groups:
        index = 0
        for line in lines:
            for seg in _segments(line, dashed):
                index += 1
                parts.append(_cube(f'{prefix}_{index:03d}', seg, width, color))
    parts.append('}\n')
    return ''.join(parts)


if __name__ == '__main__':
    OUTPUT.write_text(build(), encoding='utf-8')
    print(OUTPUT)
