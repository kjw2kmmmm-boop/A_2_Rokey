"""
씬 카메라 찾기·값 읽기 (Isaac Sim 5.x, UsdGeom.Camera).

누출 감지 노드 설정(src/solvent/config/leak_detector.yaml 의 cameras.<id>)에는 카메라 월드 위치·회전·초점거리가
들어간다. 씬의 카메라를 옮기면 이 값도 바꿔야 하므로, camera_yaml_snippet 으로 씬에서 바로 뽑아 붙여 넣는다.
"""
import numpy as np

from .transform_utils import rot_to_quat_wxyz
from .usd_utils import find_prims, world_transform


def find_cameras(stage, root_path: str = '/') -> list:
    """root_path 아래 카메라 prim 경로 목록."""
    from pxr import UsdGeom
    return [str(p.GetPath()) for p in find_prims(stage, root_path, UsdGeom.Camera)]


def camera_params(stage, path: str) -> dict:
    """
    카메라 하나의 값 (leak_detector.yaml cameras.<id> 와 같은 키).

    position_m: 월드 위치, orientation_wxyz: 월드 회전 (USD 카메라 규약: -z 를 바라보고 +y 가 위),
    focal_length_mm, horizontal_aperture_mm, vertical_aperture_mm
    """
    from pxr import Usd, UsdGeom
    prim = stage.GetPrimAtPath(path)
    if not prim.IsA(UsdGeom.Camera):
        raise RuntimeError(f'{path} 는 카메라가 아닙니다')
    camera = UsdGeom.Camera(prim)
    world = world_transform(stage, path)
    rotation = world[:3, :3]
    # 부모에 scale 이 있으면 회전 행렬 열의 길이가 1 이 아니다 → 정규화해서 회전만 남긴다
    rotation = rotation / np.linalg.norm(rotation, axis=0)
    w, x, y, z = rot_to_quat_wxyz(rotation)
    time = Usd.TimeCode.Default()
    return {
        'position_m': [round(float(v), 4) for v in world[:3, 3]],
        'orientation_wxyz': [round(float(v), 6) for v in (w, x, y, z)],
        'focal_length_mm': float(camera.GetFocalLengthAttr().Get(time)),
        'horizontal_aperture_mm': float(camera.GetHorizontalApertureAttr().Get(time)),
        'vertical_aperture_mm': float(camera.GetVerticalApertureAttr().Get(time)),
    }


def camera_yaml_snippet(stage, cameras: dict) -> str:
    """
    {'cctv1': '/World/CCTV/CCTV_NW/Camera', ...} → leak_detector.yaml 에 붙여 넣을 수 있는 글.

    (name, topic, mode 는 사람이 정하는 값이라 넣지 않는다)
    """
    lines = []
    for camera_id, path in cameras.items():
        p = camera_params(stage, path)
        lines += [f'      {camera_id}:  # {path}',
                  f"        position_m: {p['position_m']}",
                  f"        orientation_wxyz: {p['orientation_wxyz']}",
                  f"        focal_length_mm: {p['focal_length_mm']}",
                  f"        horizontal_aperture_mm: {p['horizontal_aperture_mm']}"]
    return '\n'.join(lines)
