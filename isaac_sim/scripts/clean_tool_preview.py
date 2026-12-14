"""
청소기·거치대·호스를 청소 전에도 로봇 몸체에 보이게 달아 둔다 (Isaac Sim 5.x). leak_clean_bridge 가 쓴다.

모양과 위치는 spill_physical_plan / spill_response 의 치수를 그대로 쓴다. 청소를 시작하면 make_cleaner 가 만드는
진짜 도구로 바뀐다. 이 모형은 충돌과 질량이 없어 이동과 팔 동작에 영향이 없다.
(main_robot.usd 의 cleaner_parts 는 손잡이가 없고 자리가 달라 이 청소 동작으로 잡을 수 없다.)
"""
from typing import Sequence

import numpy as np

PREVIEW_NAME = 'CleanToolPreview'


def preview_shapes(demo, response, model, params, arm_q: Sequence[float]) -> list:
    """
    거치대와 호스 도형 [(이름, 모양, 크기 m, 색 이름, base_link 기준 4x4 자세)].

    demo: spill_physical_clean, response: spill_response 모듈, arm_q: 호스 모양을 정할 팔 자세 (rad 6개)
    """
    plan_lib = demo.plan_lib
    shapes = [(f'Holster_{name}', 'cube', tuple(size), 'holster', pose)
              for name, size, pose in plan_lib.holster_parts(params)]
    points, _tautness = response.front_left_hose(
        model, params, np.asarray(arm_q, float), plan_lib.rest_pose(params), demo.HOSE_SEGMENTS,
        None, 0.0, demo.HOSE_SMOOTH_SEC)
    radius = params.hose_radius_m
    shapes += [(f'Hose_{i:02d}', 'cylinder', (radius, 1.0), 'hose', plan_lib.segment_matrix(a, b))
               for i, (a, b) in enumerate(zip(points[:-1], points[1:]))]
    shapes += [(f'HoseJoint_{i:02d}', 'sphere', (radius,), 'hose', plan_lib.make_pose(point))
               for i, point in enumerate(points[1:-1])]
    return shapes


def show(stage, base_path: str, demo, response, model, params, arm_q: Sequence[float]) -> None:
    """모형을 단다 (이미 있으면 새로 만든다). 물리 속성은 넣지 않는다."""
    from pxr import UsdGeom
    hide(stage, base_path)
    root = f'{base_path}/{PREVIEW_NAME}'
    shapes = preview_shapes(demo, response, model, params, arm_q)
    UsdGeom.Xform.Define(stage, root)
    for name, shape, size, color, pose in shapes:
        cube = shape == 'cube'
        geom = demo.usd.define_shape(stage, f'{root}/{name}', shape, (1.0, 1.0, 1.0) if cube else size,
                                     color_rgb=demo.COLORS[color])
        demo.usd.set_matrix_pose(geom.GetPrim(), pose @ np.diag([*size, 1.0]) if cube else pose)
    tool = UsdGeom.Xform.Define(stage, f'{root}/LiquidVacuum').GetPrim()
    for name, shape, size, center, rotate_deg, _collide, color in params.tool.parts():
        demo.usd.define_shape(stage, f'{root}/LiquidVacuum/{name}', shape, size, center,
                              demo.COLORS[color], rotate_xyz_deg=rotate_deg)
    demo.usd.set_matrix_pose(tool, demo.plan_lib.rest_pose(params))
    guide = UsdGeom.Xform.Define(stage, f'{root}/HoseGuide').GetPrim()
    guide.GetReferences().AddReference(str(response.HOSE_GUIDE_ASSET))
    guide.GetVariantSet('routing').SetVariantSelection('FrontLeftGuide')
    print(f'[청소 도구] 로봇에 청소기를 달았습니다: {root}')


def hide(stage, base_path: str) -> None:
    """모형을 뗀다 (진짜 도구를 붙이기 직전, 연결을 끌 때)."""
    from isaac_common import usd_utils
    usd_utils.remove_prim_if_exists(stage, f'{base_path}/{PREVIEW_NAME}')
