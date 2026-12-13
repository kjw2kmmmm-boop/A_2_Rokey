"""USD 스테이지·prim·변환·재질 헬퍼 (Isaac Sim 5.x, pxr). 단위: m, 각도는 이름에 적음."""
from typing import Callable, Optional

import numpy as np


def get_stage(require: bool = True):
    """
    지금 열린 스테이지를 돌려준다.

    require=True 면 열린 씬이 없을 때 RuntimeError (조용히 None 으로 진행하지 않게).
    """
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    if stage is None and require:
        raise RuntimeError('열린 씬이 없습니다. USD 씬을 먼저 여세요')
    return stage


def remove_prim_if_exists(stage, path: str) -> bool:
    """Path 에 prim 이 있으면 지운다 (스크립트를 다시 실행해도 두 번 생기지 않게). 지웠으면 True."""
    if stage.GetPrimAtPath(path):
        stage.RemovePrim(path)
        return True
    return False


def iter_descendants(prim, include_instance_proxies: bool = True):
    """Prim 과 그 아래 모든 prim (인스턴스 안쪽까지 보려면 include_instance_proxies=True)."""
    from pxr import Usd
    if include_instance_proxies:
        return Usd.PrimRange(prim, Usd.TraverseInstanceProxies())
    return Usd.PrimRange(prim)


def find_prims(stage, root_path: str = '/', schema=None,
               predicate: Optional[Callable] = None) -> list:
    """
    root_path 아래에서 조건에 맞는 prim 목록.

    schema: UsdGeom.Camera, UsdPhysics.RevoluteJoint 처럼 IsA 로 거를 타입 (None 이면 안 거름)
    predicate: prim → bool 추가 조건 (예: lambda p: p.GetName().startswith('joint_'))
    """
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        raise RuntimeError(f'{root_path} 가 없습니다')
    return [p for p in iter_descendants(root)
            if (schema is None or p.IsA(schema)) and (predicate is None or predicate(p))]


def vec_to_tuple(vec) -> tuple:
    """Gf.Vec3f/d → (x, y, z) float 튜플."""
    return tuple(float(v) for v in vec)


def gf_quat_to_wxyz(quat) -> tuple:
    """Gf.Quatf/d → (w, x, y, z). solvent.common.geometry 와 같은 순서."""
    imaginary = quat.GetImaginary()
    return (float(quat.GetReal()), float(imaginary[0]), float(imaginary[1]), float(imaginary[2]))


def gf_matrix_to_numpy(gf_matrix) -> np.ndarray:
    """Gf.Matrix4d (USD 행 벡터 규약) → numpy 4x4 (열 벡터 규약: p_world = M @ p_local)."""
    return np.array([[gf_matrix[i][j] for j in range(4)] for i in range(4)]).T


def numpy_to_gf_matrix(matrix: np.ndarray):
    """Numpy 4x4 (열 벡터 규약) → Gf.Matrix4d (USD 행 벡터 규약)."""
    from pxr import Gf
    return Gf.Matrix4d(np.asarray(matrix, dtype=float).T.tolist())


def world_transform(stage, path: str) -> np.ndarray:
    """Prim 의 월드 자세 (numpy 4x4, 열 벡터 규약). 물리 실행 중이면 그 순간 값."""
    from pxr import Usd, UsdGeom
    prim = stage.GetPrimAtPath(path)
    if not prim.IsValid():
        raise RuntimeError(f'{path} 가 없습니다')
    gf = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return gf_matrix_to_numpy(gf)


def set_matrix_pose(prim, matrix: np.ndarray):
    """
    Prim 의 로컬 자세를 행렬 하나로 덮어쓴다 (기존 xformOp 는 지움). 반환: 그 xformOp (매 프레임 .Set 용).

    부모가 월드 원점이 아니면 부모 기준 행렬을 넘긴다.
    """
    from pxr import UsdGeom
    xformable = UsdGeom.Xformable(prim)
    xformable.ClearXformOpOrder()
    op = xformable.AddTransformOp()
    op.Set(numpy_to_gf_matrix(matrix))
    return op


def make_preview_material(stage, path: str, color_rgb: tuple, roughness: float = 0.5,
                          **float_inputs):
    """
    색 재질(UsdPreviewSurface)을 만든다 (displayColor 만으로는 렌더러에 따라 회색으로 보일 수 있다).

    float_inputs: metallic=0.0, opacity=0.8, clearcoat=0.3 처럼 추가 float 입력
    """
    from pxr import Gf, Sdf, UsdShade
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f'{path}/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color_rgb))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(float(roughness))
    for name, value in float_inputs.items():
        shader.CreateInput(name, Sdf.ValueTypeNames.Float).Set(float(value))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return material


def bind_material(prim, material) -> None:
    """보이는 재질을 prim 에 붙인다."""
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def define_shape(stage, path: str, shape: str, size: tuple, center_m: tuple = (0.0, 0.0, 0.0),
                 color_rgb: Optional[tuple] = None, rotate_xyz_deg: Optional[tuple] = None):
    """
    기본 도형 하나를 만든다 (충돌은 physics_utils.add_collision 으로 따로).

    shape: 'cube' → size=(x, y, z) m (크기 1 큐브를 scale),
           'cylinder' → size=(반지름, 높이) m, z 축,  'sphere' → size=(반지름,) m
    center_m: 부모 기준 중심 위치, rotate_xyz_deg: 부모 기준 회전 (도)
    반환: UsdGeom 도형 객체
    """
    from pxr import Gf, UsdGeom
    scale = None
    if shape == 'cube':
        geom = UsdGeom.Cube.Define(stage, path)
        geom.CreateSizeAttr(1.0)
        scale = Gf.Vec3f(*size)
    elif shape == 'cylinder':
        geom = UsdGeom.Cylinder.Define(stage, path)
        geom.CreateRadiusAttr(size[0])
        geom.CreateHeightAttr(size[1])
        geom.CreateAxisAttr('Z')
    elif shape == 'sphere':
        geom = UsdGeom.Sphere.Define(stage, path)
        geom.CreateRadiusAttr(size[0])
    else:
        raise ValueError(f"shape 는 'cube', 'cylinder', 'sphere' 중 하나: {shape}")
    if color_rgb is not None:
        geom.CreateDisplayColorAttr([Gf.Vec3f(*color_rgb)])
    api = UsdGeom.XformCommonAPI(geom)
    api.SetTranslate(Gf.Vec3d(*center_m))
    if rotate_xyz_deg is not None:
        api.SetRotate(Gf.Vec3f(*rotate_xyz_deg))
    if scale is not None:
        api.SetScale(scale)
    return geom
