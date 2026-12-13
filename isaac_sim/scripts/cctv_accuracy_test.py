"""
CCTV 누출 위치 오차 시험: 정해 둔 바닥 위치에 웅덩이를 놓고 감지 코드가 낸 map 좌표와 비교한다.

실행 (Isaac 이 아니라 이 PC 의 터미널에서. Isaac 에는 창고 씬이 열려 있어야 한다)
    python3 isaac_sim/scripts/cctv_accuracy_test.py --host <Isaac PC 주소>

하는 일
    1. Isaac Sim VS Code 확장 포트(8226)로 짧은 코드를 보내 CCTV 4대 사진을 받는다 (Isaac PC 에 우리 파일이 없어도 된다)
    2. 웅덩이 없는 사진을 배경으로 배우고, 웅덩이를 한 곳씩 놓으며 다시 찍는다
    3. leak_detector_node 와 같은 감지기·설정(leak_detector.yaml)으로 '탱크 둘레 바닥' 누출 좌표를 구한다
    4. 카메라별 오차와, 4대를 합치는 방법별 오차를 표로 낸다

웅덩이는 세션 레이어에만 만들고 끝나면 지운다 (씬 파일에는 남지 않는다).
탱크 표면(벽) 감시는 시험하지 않는다.
"""
import argparse
import base64
import json
import math
from pathlib import Path
import socket
import sys
import time
import zlib

import cv2
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'solvent'))
from solvent.vision.leak_color_detector import (  # noqa: E402,I100
    floor_point_from_pixel, LeakColorDetector, LeakDetectorParams, tank_area_mask,
)

CONFIG = REPO_ROOT / 'src' / 'solvent' / 'config' / 'leak_detector.yaml'
CAMERA_PRIMS = {'cctv1': 'CCTV_NW', 'cctv2': 'CCTV_NE', 'cctv3': 'CCTV_SW', 'cctv4': 'CCTV_SE'}
IMAGE_SIZE_PX = (640, 360)        # cctv_ros2_bridge.py 와 같은 크기
DISC_RADIUS_M = 0.20
MATCH_RADIUS_M = 1.0              # 정답에서 이보다 먼 감지는 '엉뚱한 곳'
CALIBRATION_TOL_M = 0.01
REPLY_TIMEOUT_SEC = 40.0
# 웅덩이를 놓거나 지운 뒤 기다릴 Isaac 프레임 수. 렌더러가 이전 프레임을 섞어 그려서
# 300 프레임쯤까지 앞 웅덩이 잔상이 남는다 (실측: 나타남 약 240, 사라짐 약 290 프레임)
SETTLE_FRAMES = 450
SETTLE_TIMEOUT_SEC = 120.0

# 누출은 탱크가 놓인 자리에서만 난다: 탱크 10개의 통로 쪽 앞(북 y=5.15, 남 y=1.85) + 탱크 사이 4곳 (map, m)
DEFAULT_POINTS_M = (
    [(x, 5.15) for x in (3.1, 4.8, 6.5, 8.2, 10.4)]
    + [(x, 1.85) for x in (3.1, 4.8, 6.5, 8.2, 10.4)]
    + [(3.95, 6.0), (5.65, 6.0), (3.95, 1.0), (5.65, 1.0)])

SETUP_CODE = """
import builtins, sys
import omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom
stage = omni.usd.get_context().get_stage()
t = sys.modules.get('leak_inspect_test')
demo = getattr(t, 'demo', None)
if demo is not None and demo.loop.running:
    raise RuntimeError('leak_inspect_test is still running')
old = getattr(builtins, '_cctv_test', None)
if old:
    for a, p in old.values():
        a.detach(); p.destroy()
builtins._cctv_test = {}
for cam, name in %(cameras)r.items():
    path = '/World/CCTV/' + name + '/Camera'
    if not stage.GetPrimAtPath(path).IsA(UsdGeom.Camera):
        raise RuntimeError('no camera: ' + path)
    product = rep.create.render_product(path, %(size)r)
    annotator = rep.AnnotatorRegistry.get_annotator('rgb')
    annotator.attach([product])
    builtins._cctv_test[cam] = (annotator, product)
    pos = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(path)).ExtractTranslation()
    print(cam, *[round(v, 4) for v in pos])
# a puddle left by leak_inspect_test keeps spreading and would be detected too: hide it during this test
spill = stage.GetPrimAtPath('/World/Spill')
if spill.IsValid():
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdGeom.Imageable(spill).CreateVisibilityAttr().Set('invisible')
"""

GRAB_CODE = """
import base64, builtins, zlib
import numpy as np
image = np.asarray(builtins._cctv_test[%(cam)r][0].get_data())
if image.ndim == 3 and image.size:
    print(*image.shape[:2], base64.b64encode(zlib.compress(image[..., :3].astype('uint8').tobytes(), 1)).decode())
else:
    print('empty')
"""

FRAME_CODE = """
import omni.kit.app
print(omni.kit.app.get_app().get_update_number())
"""

DISC_CODE = """
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
stage = omni.usd.get_context().get_stage()
root = '/World/CctvTestLeak'
with Usd.EditContext(stage, stage.GetSessionLayer()):
    stage.RemovePrim(root)
    if %(show)r:
        UsdGeom.Xform.Define(stage, root)
        disc = UsdGeom.Cylinder.Define(stage, root + '/Disc')
        disc.CreateRadiusAttr(%(radius)r); disc.CreateHeightAttr(0.01)
        disc.CreateExtentAttr([(-%(radius)r, -%(radius)r, -0.005), (%(radius)r, %(radius)r, 0.005)])
        disc.AddTranslateOp().Set(Gf.Vec3d(%(x)r, %(y)r, 0.005))
        material = UsdShade.Material.Define(stage, root + '/Material')
        shader = UsdShade.Shader.Define(stage, root + '/Material/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set((0.008, 0.034, 0.014))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.16)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        UsdShade.MaterialBindingAPI.Apply(disc.GetPrim()).Bind(material)
print('ok')
"""

CLEANUP_CODE = """
import builtins
import omni.usd
from pxr import Usd, UsdGeom
stage = omni.usd.get_context().get_stage()
spill = stage.GetPrimAtPath('/World/Spill')
if spill.IsValid():
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdGeom.Imageable(spill).GetVisibilityAttr().Clear()
for annotator, product in getattr(builtins, '_cctv_test', {}).values():
    annotator.detach(); product.destroy()
builtins._cctv_test = {}
print('ok')
"""


class IsaacLink:
    """Isaac Sim VS Code 확장 포트로 코드를 보내고 출력 글을 받는다."""

    def __init__(self, host: str, port: int) -> None:
        self.address = (host, port)

    def run(self, code: str) -> str:
        """코드를 실행하고 print 출력을 돌려준다. Isaac 쪽 오류·타임아웃은 RuntimeError."""
        data = b''
        try:
            with socket.create_connection(self.address, 5.0) as link:
                link.settimeout(REPLY_TIMEOUT_SEC)
                link.sendall(code.encode())   # 보내는 쪽을 먼저 닫으면 답이 사라진다
                while True:
                    chunk = link.recv(1 << 20)
                    if not chunk:
                        raise RuntimeError('Isaac 이 답 없이 연결을 닫음')
                    data += chunk
                    if data.rstrip().endswith(b'}'):
                        try:
                            reply = json.loads(data)
                            break
                        except ValueError:
                            continue
        except OSError as error:
            raise RuntimeError(f'Isaac 연결 실패 {self.address}: {error}') from error
        if reply.get('status') != 'ok':
            raise RuntimeError(f"Isaac 오류: {reply.get('traceback') or reply}")
        return reply.get('output') or ''


def wait_frames(link: IsaacLink, frames: int = SETTLE_FRAMES) -> None:
    """Isaac 화면이 frames 번 갱신될 때까지 기다린다. 너무 느리면 RuntimeError."""
    start, deadline = int(link.run(FRAME_CODE)), time.monotonic() + SETTLE_TIMEOUT_SEC
    while int(link.run(FRAME_CODE)) - start < frames:
        if time.monotonic() > deadline:
            raise RuntimeError(f'{SETTLE_TIMEOUT_SEC:.0f}초 안에 화면이 {frames}번 갱신되지 않음')
        time.sleep(1.0)


def grab(link: IsaacLink, camera_id: str, tries: int = 5) -> np.ndarray:
    """CCTV 한 대의 지금 사진 (BGR uint8)."""
    for _ in range(tries):
        out = link.run(GRAB_CODE % {'cam': camera_id}).split()
        if len(out) == 3:
            raw = zlib.decompress(base64.b64decode(out[2]))
            rgb = np.frombuffer(raw, np.uint8).reshape(int(out[0]), int(out[1]), 3)
            return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        time.sleep(1.0)
    raise RuntimeError(f'[{camera_id}] 영상이 오지 않음')


def load_config(path: Path = CONFIG) -> tuple:
    """(LeakDetectorParams, 카메라별 보정값, 탱크 자리, ring_m, height_m). 노드와 같은 yaml 을 읽는다."""
    cfg = yaml.safe_load(path.read_text(encoding='utf-8'))['leak_detector']['ros__parameters']
    values = dict(cfg['detector'])
    hues = values['exclude_hue_ranges']
    values['exclude_hue_ranges'] = [hues[i:i + 2] for i in range(0, len(hues), 2)]
    keys = ('position_m', 'orientation_wxyz', 'focal_length_mm', 'horizontal_aperture_mm')
    calibration = {c: {k: cfg['cameras'][c][k] for k in keys} for c in CAMERA_PRIMS}
    tanks = cfg['tank_areas']
    flat, size = tanks['centers_m'], tanks['size_m']
    areas = [(flat[i], flat[i + 1], *size) for i in range(0, len(flat), 2)]
    return LeakDetectorParams(**values), calibration, areas, tanks['ring_m'], tanks['height_m']


def detect(params: LeakDetectorParams, calibration: dict, watch: np.ndarray,
           background: np.ndarray, image: np.ndarray) -> list:
    """확정된 누출들의 [(x_m, y_m, 화면 면적 비율)]. 시간은 가짜로 흘려 확정까지 간다."""
    detector = LeakColorDetector(params)
    detector.set_watch_area(watch)
    for i in range(params.warmup_frames):
        detector.update(background, float(i))
    start = float(params.warmup_frames)
    detector.update(image, start)
    _, regions = detector.update(image, start + params.confirm_sec)
    height, width = image.shape[:2]
    found = []
    for region in regions:
        if region.confirmed:
            point = floor_point_from_pixel(*region.floor_center(), width, height, **calibration)
            if point:
                found.append((*point, region.area_ratio))
    return found


def fuse(estimates: dict, calibration: dict) -> dict:
    """카메라별 (x, y, 면적) → 합치는 방법별 (x, y). 정답을 쓰지 않는 방법만."""
    def distance(camera_id: str) -> float:
        x, y, _ = estimates[camera_id]
        px, py, pz = calibration[camera_id]['position_m']
        return math.dist((x, y, 0.0), (px, py, pz))
    if not estimates:
        return {}
    points = np.array([e[:2] for e in estimates.values()])
    weights = np.array([1.0 / distance(c) ** 2 for c in estimates])
    return {'평균': tuple(points.mean(axis=0)),
            '가까운 카메라': estimates[min(estimates, key=distance)][:2],
            '거리 가중 평균': tuple((points * weights[:, None]).sum(axis=0) / weights.sum())}


def evaluate(points: list, capture, params, calibration: dict, areas: list, ring_m: float,
             height_m: float, save_dir: Path = None) -> list:
    """
    점마다 웅덩이를 놓고 잰다. 반환: [{'point', 'estimates', 'wrong', 'fused'}].

    capture(point 또는 None) → {camera_id: BGR 영상}. None 이면 웅덩이 없는 배경.
    """
    width, height = IMAGE_SIZE_PX
    watch = {c: tank_area_mask(width, height, areas, calibration[c], ring_m, height_m) for c in calibration}
    background = capture(None)
    rows = []
    for index, point in enumerate(points):
        images = capture(point)
        estimates, wrong = {}, 0
        for camera_id, image in images.items():
            found = detect(params, calibration[camera_id], watch[camera_id], background[camera_id], image)
            near = [f for f in found if math.dist(f[:2], point) <= MATCH_RADIUS_M]
            wrong += len(found) - len(near)
            if near:
                estimates[camera_id] = max(near, key=lambda f: f[2])
        rows.append({'point': point, 'estimates': estimates, 'wrong': wrong,
                     'fused': fuse(estimates, calibration)})
        if save_dir:
            sheet = np.vstack([np.hstack([images['cctv1'], images['cctv2']]),
                               np.hstack([images['cctv3'], images['cctv4']])])
            cv2.imwrite(str(save_dir / f'point_{index + 1:02d}.jpg'), sheet)
    return rows


def report(rows: list) -> str:
    """오차 표 (cm)."""
    cameras = list(CAMERA_PRIMS)
    methods = ['평균', '가까운 카메라', '거리 가중 평균']
    lines = ['정답 (x, y) m | ' + ' | '.join(cameras + methods + ['엉뚱한 곳']),
             '|'.join(['---'] * (len(cameras) + len(methods) + 2))]
    errors = {name: [] for name in cameras + methods}
    for row in rows:
        cells = []
        for name in cameras + methods:
            value = row['estimates'].get(name) or row['fused'].get(name)
            if value is None:
                cells.append('-')
                continue
            error = math.dist(value[:2], row['point']) * 100
            errors[name].append(error)
            cells.append(f'{error:.1f}')
        lines.append(f"({row['point'][0]:.2f}, {row['point'][1]:.2f}) | " + ' | '.join(cells)
                     + f" | {row['wrong']}")
    lines.append('')
    for name, values in errors.items():
        if values:
            lines.append(f'{name}: 감지 {len(values)}/{len(rows)}, 평균 {np.mean(values):.1f} cm, '
                         f'최대 {max(values):.1f} cm')
        else:
            lines.append(f'{name}: 감지 0/{len(rows)}')
    return '\n'.join(lines)


def main() -> int:
    """Isaac 에 연결해 시험하고 표를 출력한다."""
    parser = argparse.ArgumentParser(description='CCTV 누출 위치 오차 시험')
    parser.add_argument('--host', required=True, help='Isaac Sim PC 주소')
    parser.add_argument('--port', type=int, default=8226)
    parser.add_argument('--radius', type=float, default=DISC_RADIUS_M, help='웅덩이 반지름 (m)')
    parser.add_argument('--out', type=Path, default=Path.home() / 'cctv_accuracy_test', help='사진 폴더')
    args = parser.parse_args()
    params, calibration, areas, ring_m, height_m = load_config()
    args.out.mkdir(parents=True, exist_ok=True)
    link = IsaacLink(args.host, args.port)

    def disc(point) -> None:
        x, y = point or (0.0, 0.0)
        link.run(DISC_CODE % {'show': point is not None, 'radius': args.radius,
                              'x': float(x), 'y': float(y)})

    def capture(point) -> dict:
        disc(point)
        wait_frames(link)
        print('배경 촬영' if point is None else f'웅덩이 ({point[0]:.2f}, {point[1]:.2f}) 촬영', flush=True)
        images = {c: grab(link, c) for c in CAMERA_PRIMS}
        if point is None:
            for camera_id, image in images.items():
                cv2.imwrite(str(args.out / f'background_{camera_id}.jpg'), image)
                print(f'  {camera_id} 평균 밝기 {image.mean():.0f}/255')
        return images

    try:
        for line in link.run(SETUP_CODE % {'cameras': CAMERA_PRIMS, 'size': IMAGE_SIZE_PX}).splitlines():
            parts = line.split()
            if len(parts) == 4 and parts[0] in calibration:
                gap = math.dist([float(v) for v in parts[1:]], calibration[parts[0]]['position_m'])
                if gap > CALIBRATION_TOL_M:
                    print(f'⚠ {parts[0]} 실제 위치가 yaml 과 {gap * 100:.1f} cm 다름')
        rows = evaluate(DEFAULT_POINTS_M, capture, params, calibration, areas, ring_m, height_m, args.out)
        print('\n' + report(rows))
        print(f'\n사진: {args.out}')
        return 0
    except RuntimeError as error:
        print(f'실패: {error}', file=sys.stderr)
        return 1
    finally:
        for code in (DISC_CODE % {'show': False, 'radius': 0.1, 'x': 0.0, 'y': 0.0}, CLEANUP_CODE):
            try:
                link.run(code)
            except RuntimeError as error:
                print(f'정리 실패: {error}', file=sys.stderr)


if __name__ == '__main__':
    sys.exit(main())
