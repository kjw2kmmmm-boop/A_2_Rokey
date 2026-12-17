"""IBC 탱크 불량 3종(황변·오염·찌그러짐) 3D 합성 및 YOLO 자동 라벨링 오프라인 단위 테스트."""
from pathlib import Path
import sys

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from isaac_common.ibc_defect_math import (  # noqa: E402
    apply_gaussian_dent,
    BOTTLE_HALF_X_M,
    BOTTLE_HALF_Y_M,
    BOTTLE_TOP_Z_M,
    CLASS_DENT,
    CLASS_STAIN,
    CLASS_YELLOWING,
    DentSpec,
    face_is_visible,
    generate_stain_patch_mesh,
    generate_yellow_patch_layers,
    look_at_camera_world,
    outline_3d_to_yolo_polygon,
    parse_usda_inner_bottle,
    points_3d_to_yolo_polygon,
    project_points_usd_camera,
    sample_yellow_spec,
    sample_yellowing_material,
    STAIN_SURFACE_OFFSET_M,
    StainSpec,
    subdivide_quad_mesh,
    YELLOW_FACES,
    YELLOW_SPOKES,
)

IBC_TANK_USDA = (
    SCRIPTS_DIR.parent
    / 'assets'
    / 'solvent_facility'
    / 'assets'
    / 'ibc'
    / 'assets'
    / 'ibc_tank.usda'
)


def test_parse_and_subdivide_real_ibc_tank() -> None:
    """실제 ibc_tank.usda 의 InnerBottle(324 정점)을 읽어 3단계 사각 세분화하면 벽면 정점이 보강되어야 한다."""
    pts, counts, indices = parse_usda_inner_bottle(str(IBC_TANK_USDA))
    assert pts.shape == (324, 3)
    assert len(counts) == 290

    sub_pts, sub_counts, _ = subdivide_quad_mesh(pts, counts, indices, levels=3)
    assert len(sub_pts) > 15000
    assert len(sub_counts) == 288 * 64 + 2

    mid_wall = sub_pts[(np.abs(sub_pts[:, 2] - 0.42) < 0.02) & (sub_pts[:, 0] > 0.55)]
    assert len(mid_wall) >= 20


def test_gaussian_dent_deforms_target_wall_inward_only() -> None:
    """+x 벽면에 8cm 찌그러짐을 주면 +x 정점만 안쪽으로 들어가고 반대쪽 -x 벽면은 유지되어야 한다."""
    pts, counts, indices = parse_usda_inner_bottle(str(IBC_TANK_USDA))
    sub_pts, _, _ = subdivide_quad_mesh(pts, counts, indices, levels=3)

    spec = DentSpec(wall_side='+x', u_offset_m=0.0, z_height_m=0.42, depth_m=0.08, radius_m=0.18)
    deformed, dent_pts = apply_gaussian_dent(sub_pts, spec, min_label_disp_m=0.01)

    assert len(dent_pts) > 20
    # 가장 깊게 들어간 곳은 원래 x=0.558 에서 약 0.07m 이상 안쪽(x < 0.49)으로 이동해야 함
    min_dented_x = float(np.min(dent_pts[:, 0]))
    assert min_dented_x < BOTTLE_HALF_X_M - 0.065

    # 반대편(-x < -0.5) 정점은 전혀 움직이지 않아야 함
    neg_wall_mask = sub_pts[:, 0] < -0.50
    np.testing.assert_allclose(deformed[neg_wall_mask], sub_pts[neg_wall_mask], atol=1e-6)


def test_stain_patch_sits_between_bottle_and_cage() -> None:
    """+y 벽면 오염 패치는 통 표면(0.410m) 바깥 +3mm 이면서 철망(0.477m) 안쪽에 생성되어야 한다."""
    rng = np.random.default_rng(7)
    spec = StainSpec(
        wall_side='+y',
        u_offset_m=0.05,
        z_height_m=0.48,
        radius_m=0.11,
        drip_length_m=0.18,
        num_drips=3,
        rgb_color=(0.2, 0.12, 0.06),
    )
    s_pts, s_counts, _ = generate_stain_patch_mesh(spec, rng)
    assert len(s_pts) > 25
    assert len(s_counts) >= 24 + 3

    expected_y = BOTTLE_HALF_Y_M + STAIN_SURFACE_OFFSET_M
    np.testing.assert_allclose(s_pts[:, 1], expected_y, atol=1e-5)
    assert float(np.max(s_pts[:, 1])) < 0.477  # 철망 Cage 안쪽


def test_yellowing_and_3d_to_yolo_polygon_projection() -> None:
    """황변 색상 샘플링 및 3D 불량 점군의 2D YOLO-seg 정규화 폴리곤 투영이 정확해야 한다."""
    rgb, rough = sample_yellowing_material(severity=0.8)
    # 황변이므로 빨강(R) > 초록(G) > 파랑(B) 순서여야 함
    assert rgb[0] > rgb[1] > rgb[2]
    assert rough > 0.45

    pts, counts, indices = parse_usda_inner_bottle(str(IBC_TANK_USDA))
    sub_pts, _, _ = subdivide_quad_mesh(pts, counts, indices, levels=2)
    _, dent_pts = apply_gaussian_dent(
        sub_pts,
        DentSpec(wall_side='+x', u_offset_m=0.0, z_height_m=0.45, depth_m=0.08, radius_m=0.18),
    )

    cam_world = look_at_camera_world(cam_pos_m=(2.1, 0.2, 0.9), target_pos_m=(0.0, 0.0, 0.45))
    poly_dent = points_3d_to_yolo_polygon(dent_pts, CLASS_DENT, cam_world)
    poly_yellow = points_3d_to_yolo_polygon(sub_pts, CLASS_YELLOWING, cam_world, splat_radius_px=14)

    for expected_cls, line in ((CLASS_DENT, poly_dent), (CLASS_YELLOWING, poly_yellow)):
        assert line is not None
        tokens = line.split()
        assert int(tokens[0]) == expected_cls
        coords = [float(v) for v in tokens[1:]]
        assert len(coords) >= 6 and len(coords) % 2 == 0
        assert all(0.0 <= c <= 1.0 for c in coords)


def test_yellow_patch_is_partial_random_and_on_the_surface() -> None:
    """황변 얼룩은 면 바깥 0~3 mm 에 있고, 면을 벗어나지 않으며, 크기가 매번 달라야 한다."""
    rng = np.random.default_rng(3)
    surface = {'-y': (1, -BOTTLE_HALF_Y_M), '+x': (0, BOTTLE_HALF_X_M),
               '-x': (0, -BOTTLE_HALF_X_M), '+z': (2, BOTTLE_TOP_Z_M)}
    assert set(surface) == set(YELLOW_FACES)
    for face, (axis, value) in surface.items():
        widths = []
        for _ in range(40):
            layers, counts, indices = generate_yellow_patch_layers(
                sample_yellow_spec(face, rng), rng)
            assert sum(counts) == len(indices) and max(indices) < len(layers[0])
            for points in layers:
                gap = np.abs(points[:, axis]) - abs(value)
                assert gap.min() > 0.0005 and gap.max() < STAIN_SURFACE_OFFSET_M
                assert np.all(np.abs(points[:, 0]) <= BOTTLE_HALF_X_M + 0.003)
                assert np.all(np.abs(points[:, 1]) <= BOTTLE_HALF_Y_M + 0.003)
            widths.append(np.ptp(np.delete(layers[0], axis, axis=1)[:, 0]))
        assert max(widths) > 1.8 * min(widths)


def test_yellow_label_matches_patch_and_visible_faces() -> None:
    """카메라에 보이는 면만 고르고, 라벨은 테두리 안쪽을 벗어나지 않아야 한다."""
    front_camera = (0.0, -1.5, 0.6)
    assert face_is_visible('-y', front_camera)
    assert not face_is_visible('+z', front_camera)
    assert not face_is_visible('+x', front_camera)
    assert face_is_visible('+z', (0.0, -0.7, 1.5))

    rng = np.random.default_rng(5)
    layers, _, _ = generate_yellow_patch_layers(sample_yellow_spec('-y', rng), rng)
    camera = look_at_camera_world(front_camera, (0.0, 0.0, 0.45))
    line = outline_3d_to_yolo_polygon(layers[0][-YELLOW_SPOKES:], CLASS_YELLOWING, camera)
    assert line is not None
    uv, _ = project_points_usd_camera(layers[0], camera)
    label = np.array([float(v) for v in line.split()[1:]]).reshape(-1, 2) * [1280, 720]
    seen = np.clip(uv, [0, 0], [1279, 719])
    np.testing.assert_allclose(label.min(axis=0), seen.min(axis=0), atol=3.0)
    np.testing.assert_allclose(label.max(axis=0), seen.max(axis=0), atol=3.0)
