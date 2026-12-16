"""CCTV 시점 IBC 불량 합성의 모양·라벨·자르기 오프라인 테스트."""
from http.server import ThreadingHTTPServer
import importlib.util
from pathlib import Path
import re
import sys
import threading
import urllib.error
import urllib.request
import zipfile

import numpy as np
import pytest

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from isaac_common import ibc_cctv_defects as cctv  # noqa: E402,I100
from isaac_common.ibc_defect_math import (  # noqa: E402
    look_at_camera_world, parse_usda_inner_bottle,
)

TANK_USDA = SCRIPTS_DIR.parent / 'assets/solvent_facility/assets/ibc/assets/ibc_tank.usda'
CAMERA = {'cam_to_world': look_at_camera_world((0.5, -2.5, 2.5), (0.0, 0.0, 0.5)),
          'focal_length_mm': 18.0, 'horizontal_aperture_mm': 36.0}
TANK = np.eye(4)
FAR = np.full((720, 1280), np.inf, np.float32)


def test_dent_replaces_one_wall_without_gap() -> None:
    """찌그러진 벽은 가장자리가 원래 벽과 맞고, 안쪽으로만 들어가며, 통에서는 그 벽 한 장만 빠진다."""
    points, counts, indices = parse_usda_inner_bottle(str(TANK_USDA))
    for face in cctv.WALLS:
        part, scuffs = cctv.make_dent(face, np.random.default_rng(1)).parts
        number = cctv.wall_face_index(points, counts, indices, face)
        start = sum(counts[:number])
        wall = points[indices[start:start + 4]]
        for corner in wall:
            assert np.linalg.norm(part.points - corner, axis=1).min() < 0.002
        axis, sign = (0 if 'x' in face else 1), (1 if face[0] == '+' else -1)
        push = sign * (wall[0, axis] - part.points[:, axis])
        assert push.min() > -1e-4 and 0.02 < push.max() < 0.11
        np.testing.assert_allclose(np.linalg.norm(part.normals, axis=1), 1.0, atol=1e-5)
        # 긁힘 자국이 찌그러진 벽 속에 묻히지 않고 바로 앞에 있는지 (가까운 벽 점과 법선 방향 비교)
        for point in scuffs.points:
            near = np.argmin(np.linalg.norm(part.points - point, axis=1))
            assert (point - part.points[near]) @ part.normals[near] > 0.0005
        less_counts, less_indices = cctv.remove_face(counts, indices, number)
        assert len(less_counts) == len(counts) - 1 and sum(less_counts) == len(less_indices)


def test_random_defects_cover_all_classes_on_different_faces() -> None:
    """3종이 고르게 나오고, 한 탱크 안에서 면이 겹치지 않으며, 멀쩡한 탱크도 나온다."""
    rng = np.random.default_rng(2)
    tanks = [cctv.sample_tank_defects(rng) for _ in range(300)]
    seen = [sum(d.class_id == c for t in tanks for d in t) for c in range(3)]
    assert min(seen) > 0.8 * max(seen)
    assert 40 < sum(not t for t in tanks) < 110
    for defects in tanks:
        assert len({d.face for d in defects}) == len(defects)
        assert all(d.face != '+y' and d.label_polygons for d in defects)
        for part in (p for d in defects for p in d.parts):
            assert sum(part.counts) == len(part.indices) and max(part.indices) < len(part.points)


def test_hidden_part_is_not_labeled() -> None:
    """앞에 물체가 있는 쪽은 라벨에서 빠지고, 뒷쪽에서 보는 면은 라벨이 없다."""
    defect = cctv.make_dent('-y', np.random.default_rng(3))
    full = cctv.visible_mask(defect, TANK, CAMERA, FAR)
    columns = np.nonzero(full.any(axis=0))[0]
    middle = int(columns.mean())
    depth = FAR.copy()
    depth[:, :middle] = 0.5
    half = cctv.visible_mask(defect, TANK, CAMERA, depth)
    assert full.any() and half[:, middle:].any() and not half[:, :middle - 3].any()
    behind = dict(CAMERA, cam_to_world=look_at_camera_world((0.0, 2.5, 2.0), (0.0, 0.0, 0.5)))
    assert not cctv.visible_mask(defect, TANK, behind, FAR).any()


def test_own_wall_depth_does_not_hide_the_defect() -> None:
    """깨끗한 벽 자체의 깊이(몇 mm 오차 포함)를 가린 것으로 착각하지 않아야 한다."""
    for face in cctv.WALLS[:1] + ('+z',):
        defect = cctv.make_splash(face, np.random.default_rng(4))
        full = cctv.visible_mask(defect, TANK, CAMERA, FAR)
        center = np.concatenate(defect.label_polygons).mean(axis=0)
        to_camera = np.linalg.inv(CAMERA['cam_to_world'])
        normal = {'-y': [0, -1, 0], '+z': [0, 0, 1]}[face]
        # 벽 평면의 픽셀별 깊이
        v, u = np.mgrid[0:720, 0:1280]
        rays = np.stack([(u + 0.5 - 640) / 640, -(v + 0.5 - 360) / 640,
                         -np.ones_like(u, float)], axis=-1)
        n_cam, p_cam = to_camera[:3, :3] @ normal, (to_camera @ np.append(center, 1.0))[:3]
        wall_depth = (n_cam @ p_cam) / (rays @ n_cam) - 0.005
        assert (cctv.visible_mask(defect, TANK, CAMERA, wall_depth) == full).mean() > 0.9999


def test_label_view_writes_visible_and_drops_unclear() -> None:
    """화면이 실제로 변한 불량만 라벨이 되고, 변화가 안 보이면 그 사진은 버린다."""
    defect = cctv.make_yellowing('-y', np.random.default_rng(5))
    clean = np.full((720, 1280, 3), 200, np.uint8)
    dirty = clean.copy()
    dirty[cctv.visible_mask(defect, TANK, CAMERA, FAR) > 0] = (120, 180, 200)

    def label(image, defects):
        return cctv.label_view(image, clean, FAR, CAMERA, {'A': TANK}, {'A': defects},
                               np.random.default_rng(0))

    (name, crop, lines), = label(dirty, [defect])
    assert name == 'A' and crop.shape == (640, 640, 3) and len(lines) == 1
    values = np.array(lines[0].split()[1:], float)
    assert lines[0].startswith('0 ') and values.min() >= 0.0 and values.max() <= 1.0
    # 라벨 영역과 실제로 색이 바뀐 영역이 일치하는지
    painted = cctv.draw_labels(np.zeros_like(crop), lines).any(axis=2)
    changed = crop[..., 0] < 160
    rows, cols = np.nonzero(changed)
    label_rows, label_cols = np.nonzero(painted)
    assert abs(rows.min() - label_rows.min()) < 6 and abs(cols.max() - label_cols.max()) < 6
    assert label(clean, [defect]) == []
    assert label(clean, [])[0][2] == []


def test_changed_tank_asset_is_reported() -> None:
    """탱크 에셋 치수가 바뀌면 조용히 틀리지 않고 오류를 낸다."""
    points, counts, indices = parse_usda_inner_bottle(str(TANK_USDA))
    with pytest.raises(RuntimeError):
        cctv.wall_face_index(points * 1.2, counts, indices, '+x')


def test_dataset_zip_has_three_classes(tmp_path: Path) -> None:
    """Zip 안에 dataset.yaml 이 최상위에 있고 클래스가 3개다."""
    (tmp_path / 'dataset').mkdir()
    with zipfile.ZipFile(cctv.write_dataset_zip(tmp_path)) as archive:
        text = archive.read('dataset.yaml').decode()
    assert all(name in text for name in ('0: yellowing', '1: stain', '2: dent'))


def _load(path: Path):
    spec = importlib.util.spec_from_file_location(path.stem.lstrip('0123456789_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_defect_assets_match_builder_and_references_exist() -> None:
    """저장된 불량 에셋이 만드는 코드와 같고, 참조와 재질 경로가 맞아야 한다."""
    builder = _load(TANK_USDA.parents[1] / 'build_ibc_defects.py')
    for name in builder.VARIANTS:
        path = builder.IBC_DIR / 'defects' / f'{name}.usda'
        text = path.read_text(encoding='utf-8')
        assert text == builder.asset_text(name), f'{name}: build_ibc_defects.py 를 다시 실행하세요'
        assert (path.parent / re.search(r'references = @(.+?)@', text).group(1)).is_file()
        for pair in ('{}', '[]', '()'):
            assert text.count(pair[0]) == text.count(pair[1])
        own = set(re.findall(r'def Material "(\w+)"', text)) | {'Looks/IBCWhite'}
        bound = re.findall(r'material:binding = </Items/ibc_tank/([\w/]+)>', text)
        assert bound and set(bound) <= own


def test_laptop_server_saves_only_known_dataset_files(tmp_path: Path) -> None:
    """노트북 코드 서버가 학습 사진 zip 은 저장하고 다른 이름은 거절한다."""
    server_code = _load(SCRIPTS_DIR.parent / 'tetete' / '1_laptop_serve_code.py')
    server_code.DATASET_DIR = tmp_path / 'received'
    server = ThreadingHTTPServer(('127.0.0.1', 0),
                                 server_code.make_handler(b'code', threading.Event()))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    address = f'http://127.0.0.1:{server.server_port}'
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        data = bytes(range(256)) * 10000
        opener.open(f'{address}/dataset/ibc_cctv_dataset.zip', data=data, timeout=5).read()
        assert (server_code.DATASET_DIR / 'ibc_cctv_dataset.zip').read_bytes() == data
        with pytest.raises(urllib.error.HTTPError):
            opener.open(f'{address}/dataset/..%2Fother', data=b'x', timeout=5)
        assert len(list(server_code.DATASET_DIR.iterdir())) == 1
    finally:
        server.shutdown()
        server.server_close()


def test_floor_liquids_vary_in_color_and_transparency() -> None:
    """바닥 액체는 검정만이 아니라 투명한 것까지 나오고, 값이 재질 범위를 벗어나지 않는다."""
    rng = np.random.default_rng(6)
    puddles = [cctv.make_floor_puddle(rng) for _ in range(300)]
    assert all(0.0 <= v <= 1.0 for p in puddles for v in (*p.rgb, p.opacity, p.roughness))
    clear = sum(p.opacity <= 0.30 for p in puddles)
    black = sum(max(p.rgb) < 0.08 for p in puddles)
    assert 45 < clear < 110 and 60 < black < 125
    assert all(np.allclose(p.points[:, 2], cctv.FLOOR_Z_M) for p in puddles)


def test_environment_changes_stay_realistic() -> None:
    """카메라는 조금만 틀어지고, 탱크는 흰색 계열로 남고, 화질 효과는 크기와 밝기를 지킨다."""
    rng = np.random.default_rng(7)
    pose = CAMERA['cam_to_world']
    for _ in range(50):
        moved = cctv.jitter_camera(pose, rng)
        cosine = (np.trace(pose[:3, :3].T @ moved[:3, :3]) - 1) / 2
        turn = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
        assert turn < 2.7 and np.abs(moved[:3, 3] - pose[:3, 3]).max() <= 0.02
        np.testing.assert_allclose(moved[:3, :3] @ moved[:3, :3].T, np.eye(3), atol=1e-9)
        tint = cctv.sample_tank_tint(rng)
        assert min(tint) > 0.7 and max(tint) - min(tint) < 0.1
        assert all(0.7 < v <= 1.0 for v in cctv.sample_light_tint(rng))
    image = np.full((72, 128, 3), 120, np.uint8)
    worse = cctv.add_camera_effects(image, rng)
    assert worse.shape == image.shape and worse.dtype == np.uint8 and abs(worse.mean() - 120) < 4


def test_dent_label_covers_scuffs():
    """긁힘 자국이 찌그러진 곳 밖으로 뻗어도 라벨에 들어간다."""
    for seed in range(20):
        dent = cctv.make_dent('-y', np.random.default_rng(seed))
        labeled = np.concatenate(dent.label_polygons)
        for point in dent.parts[1].points:
            assert np.abs(labeled - point).max(axis=1).min() < 1e-6
