"""
IBC 탱크 외관 불량 3종(황변·오염·찌그러짐) 합성 데이터 원격 자동 생성기 (Isaac Sim 5.x).

실행 순서 (원본 에셋 파일을 전혀 수정하지 않고 메모리 상에서만 변형):
  1) GPU PC: Isaac Sim 켜기 (Extensions 에서 isaacsim.code_editor.vscode 활성화)
  2) 내 PC VS Code: 이 파일 열기 -> Ctrl+Shift+P -> Isaac Sim: Run Remotely
  3) GPU PC Isaac Sim: ▶ Play 클릭
  4) 내 PC 터미널:
       python3 -m solvent.vision.ibc_defect_receiver_node --max-samples 200

동작:
  - 창고 씬과 겹치지 않는 격리 위치(-15m, -15m, 0m)에 `/World/IBCDefectStudio`를 만들고
    `ibc_tank.usda` + `ibc_pallet.usda`를 불러온 뒤 `InnerBottle`을 2단계 사각 세분화한다.
  - 0.8초마다 카메라 각도·거리·조명을 랜덤으로 바꾸고
    [normal / yellowing / stain / dent / combo] 상태를 적용한 뒤 (황변은 앞·양옆·윗면의 일부에만),
    카메라 영상(`/ibc_synth/image_raw`)과 3D->2D 투영 YOLO 폴리곤 라벨(`/ibc_synth/label_meta`)을 내보낸다.
"""
import json
import math
import os
from pathlib import Path
import sys
from typing import List, Optional, Tuple


def _setup_paths_and_find_ibc() -> Path:
    """GPU PC 에서 isaac_sim/scripts 경로를 등록하고 ibc_pallet_preview.usda 경로를 찾는다."""
    home = Path.home()
    rel_candidates = (
        'a2_merge/isaac_sim',
        'project3/A_2_Rokey/isaac_sim',
        'A_2_Rokey/isaac_sim',
        'ros2_ws/src/A_2_Rokey/isaac_sim',
        'isaac_sim',
    )
    for rel in rel_candidates:
        base = home / rel
        scripts_dir = base / 'scripts'
        if (scripts_dir / 'isaac_common' / '__init__.py').is_file():
            if str(scripts_dir) not in sys.path:
                sys.path.insert(0, str(scripts_dir))
        ibc_usd = base / 'assets' / 'solvent_facility' / 'assets' / 'ibc' / 'ibc_pallet_preview.usda'
        if ibc_usd.is_file():
            return ibc_usd

    for root, dirs, files in os.walk(home):
        rel_parts = Path(root).relative_to(home).parts
        if len(rel_parts) >= 7:
            dirs[:] = []
        else:
            dirs[:] = [d for d in dirs if not d.startswith('.') and d not in {'build', 'install', 'log'}]
        if 'ibc_pallet_preview.usda' in files:
            found = Path(root) / 'ibc_pallet_preview.usda'
            isaac_root = found.parents[4]
            scripts_dir = isaac_root / 'scripts'
            if (scripts_dir / 'isaac_common').is_dir() and str(scripts_dir) not in sys.path:
                sys.path.insert(0, str(scripts_dir))
            return found

    raise FileNotFoundError('GPU PC 에서 ibc_pallet_preview.usda 를 찾지 못했습니다.')


IBC_PREVIEW_USD = _setup_paths_and_find_ibc()

import numpy as np  # noqa: E402
from isaac_common import ros2_bridge, sim_loop, usd_utils  # noqa: E402
from isaac_common.ibc_defect_math import (  # noqa: E402
    apply_gaussian_dent,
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
    points_3d_to_yolo_polygon,
    sample_yellow_spec,
    sample_yellowing_material,
    StainSpec,
    subdivide_quad_mesh,
    YELLOW_FACES,
    YELLOW_LAYERS,
    YELLOW_SPOKES,
)

STUDIO_ROOT = '/World/IBCDefectStudio'
TANK_ROOT = f'{STUDIO_ROOT}/IBC'
STAIN_PRIM_PATH = f'{STUDIO_ROOT}/StainPatch'
STAIN_MAT_PATH = f'{STUDIO_ROOT}/StainMaterial'
CAM_PRIM_PATH = f'{STUDIO_ROOT}/SynthCamera'
LIGHT_PRIM_PATH = f'{STUDIO_ROOT}/StudioLight'
GRAPH_PATH = f'{STUDIO_ROOT}/ROS2_SynthCam'

STUDIO_ORIGIN = np.array([-15.0, -15.0, 0.0], dtype=np.float64)
BOTTLE_Z_OFFSET = 0.15   # ibc_pallet_preview.usda 내 ibc_tank 의 z 오프셋
IMG_W = 1280
IMG_H = 720
FOCAL_MM = 17.84          # 손목 D455 컬러와 같은 수평 화각 90.5°
H_APERTURE_MM = 36.0
STEP_PERIOD_SEC = 0.85
WALLS = ('-y', '+x', '-x')          # 앞(통로 쪽), 양옆
MAX_YELLOW_PATCHES = 2
TOP_VIEW_RATIO = 0.35               # 황변 샘플 중 윗면을 내려다보는 비율
# 통 중심에서의 수평 거리 (m), 바닥에서의 높이 (m). 팔이 닿는 자세 계산 + 더 멀리 선 경우까지
WALL_VIEW_DIST_M, WALL_VIEW_HEIGHT_M = (1.15, 2.30), (0.65, 1.45)
TOP_VIEW_DIST_M, TOP_VIEW_HEIGHT_M = (0.55, 1.10), (1.50, 1.90)

IMAGE_TOPIC_ID = 'ibc_synth'          # -> /ibc_synth/image_raw
META_TOPIC = '/ibc_synth/label_meta'  # std_msgs/String (JSON)


class IBCDefectStudioRunner:
    """격리 스튜디오에서 IBC 불량 3종을 실시간 변형하며 영상과 자동 라벨을 발행한다."""

    def __init__(self, stage) -> None:
        self.stage = stage
        self.rng = np.random.default_rng(20261215)
        self.sample_id = 0
        self.elapsed_sec = 0.0
        self.pending_meta: Optional[dict] = None
        self.settle_frames = 0

        self._build_studio()
        self.bottle_prim = self._find_bottle_prim()
        self.shader_prim = self._find_white_shader_prim()

        # 원본 정점을 읽어 2단계 사각 세분화한 기준 정점(base_points)을 메모리에 보관
        from pxr import UsdGeom, Vt
        mesh = UsdGeom.Mesh(self.bottle_prim)
        orig_pts = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float32)
        orig_counts = list(mesh.GetFaceVertexCountsAttr().Get())
        orig_indices = list(mesh.GetFaceVertexIndicesAttr().Get())

        self.base_points, sub_counts, sub_indices = subdivide_quad_mesh(
            orig_pts, orig_counts, orig_indices, levels=3
        )
        mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(sub_counts))
        mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(sub_indices))
        mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(self.base_points))

        self._setup_camera_ros_graph()
        self.ros_node, self.meta_pub = self._setup_meta_publisher()
        self._randomize_next_sample()
        self.loop = sim_loop.UpdateLoop(self._on_update, 'ibc_defect_studio').start()
        print(f'[IBC 합성기] 준비 완료! 토픽: /{IMAGE_TOPIC_ID}/image_raw & {META_TOPIC}')

    def stop(self) -> None:
        """루프와 임시 프림을 정리한다."""
        self.loop.stop()
        self.ros_node.destroy_node()
        usd_utils.remove_prim_if_exists(self.stage, STUDIO_ROOT)

    def _build_studio(self) -> None:
        from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade
        usd_utils.remove_prim_if_exists(self.stage, STUDIO_ROOT)
        UsdGeom.Xform.Define(self.stage, STUDIO_ROOT)

        # 격리 바닥
        floor = UsdGeom.Cube.Define(self.stage, f'{STUDIO_ROOT}/Floor')
        floor.GetSizeAttr().Set(1.0)
        xf = UsdGeom.Xformable(floor.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(float(STUDIO_ORIGIN[0]), float(STUDIO_ORIGIN[1]), -0.05))
        xf.AddScaleOp().Set(Gf.Vec3f(6.0, 6.0, 0.1))
        floor.GetDisplayColorAttr().Set([Gf.Vec3f(0.58, 0.59, 0.60)])

        # IBC 탱크 + 팔레트 참조 (원본 파일 수정 없이 인스턴스화하지 않고 로컬 오버라이드 허용)
        tank_xf = UsdGeom.Xform.Define(self.stage, TANK_ROOT)
        tank_prim = tank_xf.GetPrim()
        tank_prim.GetReferences().AddReference(str(IBC_PREVIEW_USD))
        tank_prim.SetInstanceable(False)
        UsdGeom.Xformable(tank_prim).AddTranslateOp().Set(
            Gf.Vec3d(float(STUDIO_ORIGIN[0]), float(STUDIO_ORIGIN[1]), float(STUDIO_ORIGIN[2]))
        )

        # 보조 조명
        light = UsdLux.SphereLight.Define(self.stage, LIGHT_PRIM_PATH)
        light.GetRadiusAttr().Set(0.4)
        light.GetIntensityAttr().Set(25000.0)
        self.light_translate = UsdGeom.Xformable(light.GetPrim()).AddTranslateOp()
        self.light_translate.Set(
            Gf.Vec3d(float(STUDIO_ORIGIN[0] + 2.0), float(STUDIO_ORIGIN[1] + 1.5), 2.8)
        )
        self.light_prim = light

        # 오염 패치용 메쉬 및 재질 미리 생성
        mat = UsdShade.Material.Define(self.stage, STAIN_MAT_PATH)
        shader = UsdShade.Shader.Define(self.stage, f'{STAIN_MAT_PATH}/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        self.stain_color_in = shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
        self.stain_rough_in = shader.CreateInput('roughness', Sdf.ValueTypeNames.Float)
        self.stain_color_in.Set(Gf.Vec3f(0.22, 0.14, 0.08))
        self.stain_rough_in.Set(0.22)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')

        stain_mesh = UsdGeom.Mesh.Define(self.stage, STAIN_PRIM_PATH)
        UsdShade.MaterialBindingAPI.Apply(stain_mesh.GetPrim()).Bind(mat)
        UsdGeom.Xformable(stain_mesh.GetPrim()).AddTranslateOp().Set(
            Gf.Vec3d(
                float(STUDIO_ORIGIN[0]),
                float(STUDIO_ORIGIN[1]),
                float(STUDIO_ORIGIN[2] + BOTTLE_Z_OFFSET),
            )
        )
        self.stain_mesh = stain_mesh

        self.yellow_layers = [
            [self._make_yellow_layer(slot, layer) for layer in range(len(YELLOW_LAYERS))]
            for slot in range(MAX_YELLOW_PATCHES)
        ]

        # 전용 촬영 카메라
        cam = UsdGeom.Camera.Define(self.stage, CAM_PRIM_PATH)
        cam.GetFocalLengthAttr().Set(FOCAL_MM)
        cam.GetHorizontalApertureAttr().Set(H_APERTURE_MM)
        cam.GetVerticalApertureAttr().Set(H_APERTURE_MM * (IMG_H / float(IMG_W)))
        self.cam_xform_op = usd_utils.set_matrix_pose(cam.GetPrim(), np.eye(4))

    def _make_yellow_layer(self, slot: int, layer: int) -> tuple:
        """황변 얼룩 한 층의 (메쉬, 색 입력, 거칠기 입력)을 만든다. 색은 샘플마다 바꾼다."""
        from pxr import Gf, Sdf, UsdGeom, UsdShade
        name = f'{STUDIO_ROOT}/Yellow_{slot}_{layer}'
        material = UsdShade.Material.Define(self.stage, f'{name}_Material')
        shader = UsdShade.Shader.Define(self.stage, f'{name}_Material/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        color = shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
        roughness = shader.CreateInput('roughness', Sdf.ValueTypeNames.Float)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        mesh = UsdGeom.Mesh.Define(self.stage, name)
        mesh.CreateSubdivisionSchemeAttr('none')
        mesh.CreateDoubleSidedAttr(True)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
        UsdGeom.Xformable(mesh.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(
            float(STUDIO_ORIGIN[0]), float(STUDIO_ORIGIN[1]),
            float(STUDIO_ORIGIN[2] + BOTTLE_Z_OFFSET)))
        UsdGeom.Imageable(mesh.GetPrim()).MakeInvisible()
        return mesh, color, roughness

    def _pick_yellow_faces(self, main_face: str, camera_bottle: tuple) -> List[str]:
        """보고 있는 면 하나, 그리고 절반은 카메라에 같이 보이는 다른 면까지 고른다."""
        others = [f for f in YELLOW_FACES if f != main_face and face_is_visible(f, camera_bottle)]
        if others and self.rng.random() < 0.5:
            return [main_face, str(self.rng.choice(others))]
        return [main_face]

    def _show_yellow_patch(self, slot: int, face: str) -> np.ndarray:
        """무작위 황변 얼룩을 보이게 하고 바깥 테두리 점(통 좌표 m)을 돌려준다."""
        from pxr import Gf, UsdGeom, Vt
        spec = sample_yellow_spec(face, self.rng)
        layers, counts, indices = generate_yellow_patch_layers(spec, self.rng)
        for points, (_, strength, _), (mesh, color, rough) in zip(
                layers, YELLOW_LAYERS, self.yellow_layers[slot]):
            rgb, roughness = sample_yellowing_material(spec.severity * strength, self.rng)
            mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
            mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(counts))
            mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(indices))
            color.Set(Gf.Vec3f(*rgb))
            rough.Set(float(roughness))
            UsdGeom.Imageable(mesh.GetPrim()).MakeVisible()
        return layers[0][-YELLOW_SPOKES:]

    def _find_bottle_prim(self):
        found = usd_utils.find_prims(
            self.stage, TANK_ROOT, predicate=lambda p: p.GetName() == 'InnerBottle'
        )
        if not found:
            raise RuntimeError('InnerBottle 프림을 찾지 못했습니다.')
        return found[0]

    def _find_white_shader_prim(self):
        found = usd_utils.find_prims(
            self.stage,
            TANK_ROOT,
            predicate=lambda p: p.GetName() == 'Surface' and 'IBCWhite' in str(p.GetPath()),
        )
        return found[0] if found else None

    def _setup_camera_ros_graph(self) -> None:
        ros2_bridge.enable_extension()
        edits = ros2_bridge.base_edits()
        ros2_bridge.add_camera_publishers(
            edits,
            cameras={IMAGE_TOPIC_ID: CAM_PRIM_PATH},
            width_px=IMG_W,
            height_px=IMG_H,
            frame_skip_count=4,
        )
        ros2_bridge.apply_graph_edits(self.stage, GRAPH_PATH, edits, replace=True)

    def _setup_meta_publisher(self):
        import rclpy
        from std_msgs.msg import String
        self._rclpy = rclpy
        self._String = String
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node(f'ibc_defect_studio_{os.getpid()}')
        pub = node.create_publisher(String, META_TOPIC, 10)
        return node, pub

    def _set_bottle_color(self, rgb: Tuple[float, float, float], roughness: float) -> None:
        from pxr import Gf, UsdGeom, UsdShade
        UsdGeom.Mesh(self.bottle_prim).GetDisplayColorAttr().Set([Gf.Vec3f(*rgb)])
        if self.shader_prim is not None:
            shader = UsdShade.Shader(self.shader_prim)
            diff_in = shader.GetInput('diffuseColor')
            rough_in = shader.GetInput('roughness')
            if diff_in:
                diff_in.Set(Gf.Vec3f(*rgb))
            if rough_in:
                rough_in.Set(float(roughness))

    def _randomize_next_sample(self) -> None:
        from pxr import Gf, UsdGeom, Vt
        self.sample_id += 1
        modes = ['normal', 'yellowing', 'stain', 'dent', 'combo']
        mode = modes[self.sample_id % len(modes)]
        # 뒤(+y)는 창고 벽 쪽이라 로봇 카메라로 볼 수 없어 뺀다
        wall = str(self.rng.choice(WALLS))
        view_top = mode == 'yellowing' and self.rng.random() < TOP_VIEW_RATIO

        # 1) 카메라: 손목 카메라가 실제로 설 수 있는 거리·높이. 윗면을 볼 때는 더 가까이, 더 높이
        wall_angles = {'+x': 0.0, '-x': math.pi, '-y': -0.5 * math.pi}
        azim = wall_angles[wall] + float(self.rng.uniform(-0.52, 0.52))
        dist = float(self.rng.uniform(*(TOP_VIEW_DIST_M if view_top else WALL_VIEW_DIST_M)))
        cam_z = float(self.rng.uniform(*(TOP_VIEW_HEIGHT_M if view_top else WALL_VIEW_HEIGHT_M)))
        cam_pos = (
            float(STUDIO_ORIGIN[0] + dist * math.cos(azim)),
            float(STUDIO_ORIGIN[1] + dist * math.sin(azim)),
            cam_z,
        )
        target_z = BOTTLE_TOP_Z_M if view_top else 0.45
        target_pos = (
            float(STUDIO_ORIGIN[0]),
            float(STUDIO_ORIGIN[1]),
            float(BOTTLE_Z_OFFSET + target_z + self.rng.uniform(-0.08, 0.08)),
        )
        cam_to_world = look_at_camera_world(cam_pos, target_pos)
        usd_utils.set_matrix_pose(self.stage.GetPrimAtPath(CAM_PRIM_PATH), cam_to_world)

        # 조명 랜덤화
        self.light_prim.GetIntensityAttr().Set(float(self.rng.uniform(15000.0, 38000.0)))
        self.light_translate.Set(
            Gf.Vec3d(
                float(STUDIO_ORIGIN[0] + 2.2 * math.cos(azim + 0.6)),
                float(STUDIO_ORIGIN[1] + 2.2 * math.sin(azim + 0.6)),
                float(self.rng.uniform(2.2, 3.3)),
            )
        )

        # 2) 기본 정상 상태로 리셋
        cur_pts = self.base_points.copy()
        self._set_bottle_color((0.92, 0.92, 0.88), 0.40)
        UsdGeom.Imageable(self.stain_mesh.GetPrim()).MakeInvisible()
        for slot_layers in self.yellow_layers:
            for mesh, _, _ in slot_layers:
                UsdGeom.Imageable(mesh.GetPrim()).MakeInvisible()

        bottle_world_offset = np.array(
            [STUDIO_ORIGIN[0], STUDIO_ORIGIN[1], STUDIO_ORIGIN[2] + BOTTLE_Z_OFFSET],
            dtype=np.float32,
        )
        yolo_lines: List[str] = []

        # 3) 불량 합성 및 3D 투영 라벨 추출
        do_yellow = mode == 'yellowing' or (mode == 'combo' and self.rng.random() < 0.5)
        do_stain = mode == 'stain' or mode == 'combo'
        do_dent = mode == 'dent' or (mode == 'combo' and self.rng.random() < 0.6)
        yellow_faces: List[str] = []
        if do_yellow:
            camera_bottle = tuple(np.asarray(cam_pos) - bottle_world_offset)
            yellow_faces = self._pick_yellow_faces('+z' if view_top else wall, camera_bottle)
            if do_dent:
                # 통 메쉬가 벽에서 약 10 cm 간격이라, 찌그러진 벽에 얼룩을 겹치면 일부가 통 속에 묻혀
                # 라벨과 어긋난다. 황변은 다른 면에만 두고, 다른 면이 안 보이면 찌그러짐을 뺀다.
                other_faces = [face for face in yellow_faces if face != wall]
                do_dent = bool(other_faces)
                yellow_faces = other_faces or yellow_faces

        if do_stain:
            stain_palettes = [
                (0.18, 0.11, 0.06),  # 폐유 암갈색
                (0.10, 0.10, 0.11),  # 검은 오일
                (0.38, 0.24, 0.08),  # 황갈색 화학액
            ]
            s_color = stain_palettes[int(self.rng.integers(0, len(stain_palettes)))]
            s_spec = StainSpec(
                wall_side=wall,
                u_offset_m=float(self.rng.uniform(-0.18, 0.18)),
                z_height_m=float(self.rng.uniform(0.32, 0.58)),
                radius_m=float(self.rng.uniform(0.07, 0.15)),
                drip_length_m=float(self.rng.uniform(0.10, 0.24)),
                num_drips=int(self.rng.integers(2, 5)),
                rgb_color=s_color,
            )
            s_pts, s_counts, s_indices = generate_stain_patch_mesh(s_spec, self.rng)
            self.stain_mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(s_pts))
            self.stain_mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(s_counts))
            self.stain_mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(s_indices))
            self.stain_color_in.Set(Gf.Vec3f(*s_color))
            UsdGeom.Imageable(self.stain_mesh.GetPrim()).MakeVisible()

            line = points_3d_to_yolo_polygon(
                s_pts + bottle_world_offset,
                CLASS_STAIN,
                cam_to_world,
                focal_length_mm=FOCAL_MM,
                horizontal_aperture_mm=H_APERTURE_MM,
                width_px=IMG_W,
                height_px=IMG_H,
                splat_radius_px=10,
            )
            if line:
                yolo_lines.append(line)

        if do_dent:
            d_spec = DentSpec(
                wall_side=wall,
                u_offset_m=float(self.rng.uniform(-0.16, 0.16)),
                z_height_m=float(self.rng.uniform(0.28, 0.56)),
                depth_m=float(self.rng.uniform(0.055, 0.095)),
                radius_m=float(self.rng.uniform(0.13, 0.21)),
            )
            cur_pts, dent_pts = apply_gaussian_dent(cur_pts, d_spec, min_label_disp_m=0.010)
            if len(dent_pts) >= 4:
                line = points_3d_to_yolo_polygon(
                    dent_pts + bottle_world_offset,
                    CLASS_DENT,
                    cam_to_world,
                    focal_length_mm=FOCAL_MM,
                    horizontal_aperture_mm=H_APERTURE_MM,
                    width_px=IMG_W,
                    height_px=IMG_H,
                    splat_radius_px=12,
                )
                if line:
                    yolo_lines.append(line)

        for slot, face in enumerate(yellow_faces):
            outline = self._show_yellow_patch(slot, face)
            line = outline_3d_to_yolo_polygon(
                outline + bottle_world_offset,
                CLASS_YELLOWING,
                cam_to_world,
                focal_length_mm=FOCAL_MM,
                horizontal_aperture_mm=H_APERTURE_MM,
                width_px=IMG_W,
                height_px=IMG_H,
            )
            if line:
                yolo_lines.append(line)

        UsdGeom.Mesh(self.bottle_prim).GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(cur_pts))
        self.pending_meta = {
            'sample_id': self.sample_id,
            'mode': mode,
            'wall': wall,
            'yellow_faces': yellow_faces,
            'yolo_lines': yolo_lines,
        }
        self.settle_frames = 6   # 렌더링이 반영된 뒤 메타데이터를 내보내기 위한 안정화 프레임

    def _on_update(self, dt_sec: float) -> None:
        self._rclpy.spin_once(self.ros_node, timeout_sec=0.0)
        if self.settle_frames > 0:
            self.settle_frames -= 1
            if self.settle_frames == 0 and self.pending_meta is not None:
                msg = self._String(data=json.dumps(self.pending_meta, ensure_ascii=False))
                self.meta_pub.publish(msg)
            return

        self.elapsed_sec += dt_sec
        if self.elapsed_sec >= STEP_PERIOD_SEC:
            self.elapsed_sec = 0.0
            self._randomize_next_sample()


def start() -> IBCDefectStudioRunner:
    """현재 스테이지에 IBC 불량 합성 스튜디오를 시작한다 (재실행 시 기존 것 교체)."""
    import builtins
    prev = getattr(builtins, '_ibc_defect_runner', None)
    if prev is not None:
        try:
            prev.stop()
        except Exception as exc:
            print(f'[IBC 합성기] 이전 인스턴스 정리 경고: {exc}')
    stage = usd_utils.get_stage()
    runner = IBCDefectStudioRunner(stage)
    builtins._ibc_defect_runner = runner
    return runner


if __name__ == '__main__' or 'omni' in sys.modules:
    start()
