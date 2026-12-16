"""
CCTV 4대 시점의 IBC 불량(노후 황변·검은 튐 얼룩·가벼운 파손) 학습 사진을 자동으로 만든다 (Isaac Sim 5.x).

실행 (solvent_warehouse.usda 를 연 상태에서. ROS 는 필요 없다. ▶ Play 는 스스로 켜고 끈다)
    Window → Script Editor → 이 파일 열기 → Run
    또는 VS Code 에서 tetete/6_ibc_defects_remotely.py 를 Run Remotely (Isaac PC 에 파일이 없어도 된다)
    중간에 멈추기: Script Editor 에서  import builtins; builtins._ibc_cctv_synth.stop()

하는 일
    1. 환경(조명·탱크 색·CCTV 각도)을 정하고 불량이 없는 화면과 깊이를 찍는다
    2. 탱크마다 불량 0~3개를 무작위로 붙이고 CCTV 4대로 찍는다 (환경 하나에 SCENES_PER_ENVIRONMENT 번)
    3. 깊이로 철망·옆 탱크·로봇에 가린 부분을 빼고, 깨끗한 화면과 비교해 눈에 안 보이는 불량은 버린다
    4. 탱크별로 잘라 640x640 사진과 YOLO-seg 라벨을 저장한다

도메인 랜덤화 (환경변수 IBC_SYNTH_RANDOMIZE=0 이면 아래를 끈다. 켠 것과 끈 것의 점수를 비교할 때 쓴다)
    천장 조명 6개의 밝기를 따로 바꿈(빛 방향이 달라진다)·조명 색, 탱크 원래 색, CCTV 각도 ±1.5도,
    카메라 흐림·잡음·압축. 불량 모양과 바닥 액체(검정·갈색·호박색·투명·우윳빛·청록)는 항상 무작위다.

결과 (Isaac 을 켠 PC 의 ~/ibc_cctv_dataset)
    preview/               라벨을 그린 사진. 학습 전에 먼저 눈으로 확인한다
    ibc_cctv_dataset.zip   Colab 에 올려 ibc_defect_train_colab.py 로 학습

씬 파일은 바꾸지 않는다: 모두 세션 레이어에만 만들고, 끝나면 지운다.
빈 주입 작업장 A·B 에는 촬영하는 동안만 탱크를 놓는다 (주입 중 튀는 곳이 여기다).
"""
import os
from pathlib import Path
import shutil
import sys
import traceback
import urllib.request


def _add_isaac_scripts_to_path() -> None:
    """isaac_sim/scripts 를 sys.path 에 넣는다 (Script Editor 는 __file__ 이 없을 수 있다)."""
    candidates = [os.environ.get('ISAAC_SCRIPTS_DIR', ''), os.getcwd(),
                  '~/a2_merge/isaac_sim/scripts', '~/project3/A_2_Rokey/isaac_sim/scripts',
                  '~/A_2_Rokey/isaac_sim/scripts']
    try:
        candidates.insert(0, os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    for folder in (os.path.expanduser(c) for c in candidates if c):
        if os.path.isfile(os.path.join(folder, 'isaac_common', 'ibc_cctv_defects.py')):
            if folder not in sys.path:
                sys.path.insert(0, folder)
            return
    raise RuntimeError('isaac_common/ibc_cctv_defects.py 를 찾지 못했습니다. ISAAC_SCRIPTS_DIR 환경변수에 '
                       'isaac_sim/scripts 경로를 넣으세요')


_add_isaac_scripts_to_path()

import cv2  # noqa: E402,I100
import numpy as np  # noqa: E402
from isaac_common import ibc_cctv_defects as defects_math  # noqa: E402,I100
from isaac_common import sim_loop, usd_utils  # noqa: E402
from ibc_defect_show import make_bottles_opaque  # noqa: E402,I100

SCENE_COUNT = int(os.environ.get('IBC_SYNTH_SCENES', '120'))   # 불량 배치 수. 한 배치에 탱크 사진 약 30장
UPLOAD_URL = os.environ.get('IBC_SYNTH_UPLOAD_URL', '')        # 있으면 결과를 노트북으로도 보낸다
RANDOMIZE = os.environ.get('IBC_SYNTH_RANDOMIZE', '1') != '0'
SCENES_PER_ENVIRONMENT = 4 if RANDOMIZE else 10
VAL_EVERY = 5                    # 배치 5개 중 1개는 통째로 검증용 (같은 배치가 학습·검증에 나뉘면 점수가 부풀려진다)
# 렌더러가 이전 프레임을 섞어 그려 잔상이 남는다 (cctv_accuracy_test.py 실측 약 300 프레임)
SETTLE_FRAMES = 450
STAGE_READY_FRAMES = 60
LIGHT_SCALE_RANGE = (0.6, 1.4)    # 전체 밝기
EACH_LIGHT_RANGE = (0.3, 1.5)     # 조명 하나하나. 한쪽이 어두우면 찌그러진 곳의 음영이 달라진다
PUDDLE_RATIO = 0.4
PREVIEW_COUNT = 80
RANDOM_SEED = 20261215
IMAGE_SIZE_PX = (1280, 720)      # cctv_ros2_bridge.py 와 같은 크기
OUTPUT_DIR = Path.home() / 'ibc_cctv_dataset'
ROOT_PATH = '/World/IbcCctvSynth'
CAMERAS = {'cctv1': '/World/CCTV/CCTV_NW/Camera', 'cctv2': '/World/CCTV/CCTV_NE/Camera',
           'cctv3': '/World/CCTV/CCTV_SW/Camera', 'cctv4': '/World/CCTV/CCTV_SE/Camera'}
# 씬에서 비어 있는 주입 작업장: (x m, y m, 회전 도). 저장 탱크처럼 앞면이 통로를 본다
FILLING_SPOTS = {'Filling_A': (10.4, 6.0, 0.0), 'Filling_B': (10.4, 1.0, 180.0)}
TANK_ASSET = 'ibc_pallet_preview.usda'


class CctvDefectSynth:
    """불량을 붙이고 CCTV 4대로 찍어 저장하는 일을 매 프레임 조금씩 진행한다."""

    def __init__(self) -> None:
        import omni.timeline
        self.stage = usd_utils.get_stage()
        self.rng = np.random.default_rng(RANDOM_SEED)
        omni.timeline.get_timeline_interface().stop()    # 처음 자리에서 시작한다. 재생은 _on_update 가 켠다
        self.saved = {'train': 0, 'val': 0}
        self.class_counts = [0, 0, 0]
        self.previews = 0
        self.annotators = {}
        self.changed_bottles = []
        self.finished = False
        if OUTPUT_DIR.exists():                          # 지난 결과는 지우지 않고 옆으로 옮긴다
            backup = OUTPUT_DIR.with_name(f'{OUTPUT_DIR.name}_{int(OUTPUT_DIR.stat().st_mtime)}')
            shutil.move(str(OUTPUT_DIR), str(backup))
            print(f'[ibc_cctv] 지난 결과를 옮김: {backup}')
        for kind in ('images', 'labels'):
            for split in ('train', 'val'):
                (OUTPUT_DIR / 'dataset' / kind / split).mkdir(parents=True)
        (OUTPUT_DIR / 'preview').mkdir()
        try:
            with self._session():
                usd_utils.remove_prim_if_exists(self.stage, ROOT_PATH)
                self.stage.DefinePrim(ROOT_PATH, 'Xform')
                self._add_filling_tanks()
                self.frozen = self._freeze_tanks()
            self.bottles = self._find_bottles()
            self.tanks = {name: usd_utils.world_transform(self.stage, str(prim.GetPath()))
                          for name, prim in self.bottles.items()}
            self.lights = self._find_lights('GetIntensityAttr')
            self.light_colors = self._find_lights('GetColorAttr')
            self.tank_colors = self._find_tank_colors()
            with self._session():
                self.opaque = make_bottles_opaque(self.stage, self.bottles.values())
            self.tints = dict.fromkeys(self.tanks, (1.0, 1.0, 1.0))
            self.cameras = {}                            # _run 에서 씬이 안정된 뒤 만든다
        except Exception:
            self._cleanup()
            raise
        self.steps = self._run()
        self.loop = sim_loop.UpdateLoop(self._on_update, 'ibc_cctv_synth',
                                        only_while_playing=False).start()
        print(f'[ibc_cctv] 탱크 {len(self.tanks)}개, 조명 {len(self.lights)}개, 배치 {SCENE_COUNT}번, '
              f'도메인 랜덤화 {"켬" if RANDOMIZE else "끔"}')

    def stop(self) -> None:
        """멈추고 지금까지 저장한 사진으로 zip 을 만든다. 씬에 붙인 것은 모두 지운다."""
        if self.finished:
            return
        self.finished = True
        self.loop.stop()
        self._cleanup()
        if sum(self.saved.values()):
            print(f'[ibc_cctv] 끝. {self.saved}, 라벨 [황변, 얼룩, 파손]={self.class_counts}')
            target = defects_math.write_dataset_zip(OUTPUT_DIR)
            print(f'[ibc_cctv] 압축: {target}')
            self._send(target)

    def _send(self, path: Path) -> None:
        """파일을 노트북(1_laptop_serve_code.py)으로 보낸다. 못 보내도 Isaac PC 의 파일은 남는다."""
        if not UPLOAD_URL:
            return
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        try:
            with path.open('rb') as file:
                request = urllib.request.Request(
                    f'{UPLOAD_URL}/dataset/{path.name}', data=file, method='POST',
                    headers={'Content-Length': str(path.stat().st_size)})
                opener.open(request, timeout=60).read()
            print(f'[ibc_cctv] 노트북으로 보냄: {path.name}')
        except OSError as error:
            print(f'[ibc_cctv] 노트북으로 보내지 못했습니다 ({error}). 파일은 여기 있습니다: {path}')

    def _report(self, text: str) -> None:
        """진행 상황과 오류를 Isaac 콘솔에 찍고, 노트북 터미널에도 보낸다."""
        print(f'[ibc_cctv] {text}')
        if UPLOAD_URL:
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            try:
                opener.open(f'{UPLOAD_URL}/report', data=text.encode(), timeout=5).read()
            except OSError as error:
                print(f'[ibc_cctv] 노트북에 알리지 못했습니다: {error}')

    def _send_preview_sheet(self) -> None:
        """지금까지의 라벨 그림 12장을 한 장으로 모아 보낸다 (학습 전에 라벨을 눈으로 확인하게)."""
        images = [cv2.resize(cv2.imread(str(p)), (480, 480))
                  for p in sorted((OUTPUT_DIR / 'preview').glob('*.jpg'))[:12]]
        if not images:
            return
        images += [np.zeros_like(images[0])] * (-len(images) % 4)
        sheet = np.vstack([np.hstack(images[i:i + 4]) for i in range(0, len(images), 4)])
        path = OUTPUT_DIR / 'preview_sheet.jpg'
        cv2.imwrite(str(path), sheet)
        self._send(path)

    def _session(self):
        """이 안에서 바꾼 것은 세션 레이어에만 남는다 (씬 파일에 저장되지 않는다)."""
        from pxr import Usd
        return Usd.EditContext(self.stage, self.stage.GetSessionLayer())

    def _cleanup(self) -> None:
        import omni.timeline
        for annotator, product in self.annotators.values():
            # 하나가 실패해도 나머지는 지운다. 안 지운 화면은 계속 렌더링돼 Isaac 이 느려진다
            for release in (*(item.detach for item in annotator.values()), product.destroy):
                try:
                    release()
                except Exception as error:
                    print(f'[ibc_cctv] 촬영 장치 정리 중 오류: {error}')
        self.annotators = {}
        omni.timeline.get_timeline_interface().stop()
        with self._session():
            self._restore_bottles()
            for attribute in getattr(self, 'frozen', []):
                if attribute.IsValid():
                    attribute.Clear()
            for attribute, _ in (*getattr(self, 'lights', []), *getattr(self, 'light_colors', []),
                                 *getattr(self, 'tank_colors', {}).values()):
                attribute.Clear()
            for attribute in getattr(self, 'opaque', []):
                if attribute.IsValid():
                    attribute.Clear()
            usd_utils.remove_prim_if_exists(self.stage, ROOT_PATH)

    def _find_bottles(self) -> dict:
        """{탱크 이름: InnerBottle prim}. 예: .../North_1/ibc_tank/InnerBottle → North_1."""
        found = {}
        for prim in usd_utils.find_prims(self.stage, '/World',
                                         predicate=lambda p: p.GetName() == 'InnerBottle'):
            if prim.IsInstanceProxy():
                raise RuntimeError(f'{prim.GetPath()} 가 인스턴스라 모양을 바꿀 수 없습니다')
            found[prim.GetParent().GetParent().GetName()] = prim
        if not found:
            raise RuntimeError('씬에 IBC 탱크가 없습니다. solvent_warehouse.usda 를 열었는지 확인하세요')
        return found

    def _freeze_tanks(self) -> list:
        """
        재생하는 동안 탱크가 물리로 움직이지 않게 강체를 끈다. 반환: 끝나고 되돌릴 속성.

        Isaac 5.1 은 재생 중일 때만 촬영 장치가 사진을 준다. 라벨은 처음 탱크 자리로 계산하므로 탱크가 밀리면 어긋난다.
        """
        from pxr import UsdPhysics
        frozen = []
        for prim in usd_utils.find_prims(self.stage, '/World',
                                         predicate=lambda p: p.HasAPI(UsdPhysics.RigidBodyAPI)):
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI) or prim.IsInstanceProxy():
                continue
            attribute = UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr()
            attribute.Set(False)
            frozen.append(attribute)
        return frozen

    def _add_filling_tanks(self) -> None:
        from pxr import Gf, UsdGeom
        existing = self._find_bottles()
        taken = [usd_utils.world_transform(self.stage, str(p.GetPath()))[:2, 3]
                 for p in existing.values()]
        tank = next(iter(existing.values())).GetParent().GetParent()
        asset = next((spec.layer.realPath for spec in tank.GetPrimStack()
                      if spec.layer.realPath.endswith(TANK_ASSET)), None)
        if asset is None:
            raise RuntimeError(f'탱크 에셋 {TANK_ASSET} 경로를 찾지 못했습니다')
        for name, (x, y, yaw_deg) in FILLING_SPOTS.items():
            if any(np.hypot(*(center - [x, y])) < 1.0 for center in taken):
                continue                                 # 지게차가 이미 탱크를 갖다 놓은 씬
            xform = UsdGeom.Xform.Define(self.stage, f'{ROOT_PATH}/{name}')
            xform.GetPrim().GetReferences().AddReference(asset)
            xform.ClearXformOpOrder()
            xform.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
            xform.AddRotateZOp().Set(yaw_deg)

    def _find_lights(self, getter: str) -> list:
        """씬의 모든 조명에서 [(속성, 원래 값)]. getter 는 UsdLux.LightAPI 의 함수 이름."""
        from pxr import UsdLux
        lights = [getattr(UsdLux.LightAPI(p), getter)() for p in self.stage.Traverse()
                  if p.HasAPI(UsdLux.LightAPI)]
        return [(attribute, attribute.Get()) for attribute in lights
                if attribute and attribute.Get() is not None]

    def _find_tank_colors(self) -> dict:
        """{탱크 이름: (통 재질의 색 속성, 원래 색)}."""
        found = {}
        for name, bottle in self.bottles.items():
            path = bottle.GetParent().GetPath().AppendPath('Looks/IBCWhite/Surface')
            attribute = self.stage.GetPrimAtPath(path).GetAttribute('inputs:diffuseColor')
            if not attribute:
                raise RuntimeError(f'통 재질을 찾지 못했습니다: {path}')
            found[name] = (attribute, attribute.Get())
        return found

    def _change_environment(self) -> None:
        """조명·탱크 색·CCTV 각도를 새로 정한다. RANDOMIZE 가 꺼져 있으면 전체 밝기만 바꾼다."""
        from pxr import Gf
        rng = self.rng
        scale = float(rng.uniform(*LIGHT_SCALE_RANGE))
        with self._session():
            for attribute, original in self.lights:
                each = float(rng.uniform(*EACH_LIGHT_RANGE)) if RANDOMIZE else 1.0
                attribute.Set(float(original) * scale * each)
            if not RANDOMIZE:
                return
            light_tint = defects_math.sample_light_tint(rng)
            for attribute, original in self.light_colors:
                attribute.Set(Gf.Vec3f(*(a * b for a, b in zip(original, light_tint))))
            for name, (attribute, original) in self.tank_colors.items():
                self.tints[name] = defects_math.sample_tank_tint(rng)
                color = [min(a * b, 1.0) for a, b in zip(original, self.tints[name])]
                attribute.Set(Gf.Vec3f(*color))
            for name, camera in self.cameras.items():
                camera['cam_to_world'] = defects_math.jitter_camera(self.camera_poses[name], rng)
                usd_utils.set_matrix_pose(self.stage.GetPrimAtPath(f'{ROOT_PATH}/{name}'),
                                          camera['cam_to_world'])

    def _setup_cameras(self) -> dict:
        """CCTV 4대를 복사해 쓴다 (각도를 흔들어도 씬의 진짜 CCTV 는 그대로다)."""
        import omni.replicator.core as rep
        from pxr import UsdGeom
        cameras = {}
        self.camera_poses = {}
        for name, path in CAMERAS.items():
            prim = self.stage.GetPrimAtPath(path)
            if not prim.IsValid():
                raise RuntimeError(f'CCTV 카메라가 없습니다: {path}')
            pose = usd_utils.world_transform(self.stage, path)
            pose[:3, :3] /= np.linalg.norm(pose[:3, :3], axis=0)
            copied = f'{ROOT_PATH}/{name}'
            with self._session():
                camera = UsdGeom.Camera.Define(self.stage, copied)
                camera.SetFromCamera(UsdGeom.Camera(prim).GetCamera())
                usd_utils.set_matrix_pose(camera.GetPrim(), pose)
            self.camera_poses[name] = pose
            cameras[name] = {
                'cam_to_world': pose,
                'focal_length_mm': float(prim.GetAttribute('focalLength').Get()),
                'horizontal_aperture_mm': float(prim.GetAttribute('horizontalAperture').Get()),
            }
            product = rep.create.render_product(copied, IMAGE_SIZE_PX)
            annotator = {key: rep.AnnotatorRegistry.get_annotator(key)
                         for key in ('rgb', 'distance_to_image_plane')}
            for item in annotator.values():
                item.attach([product])
            self.annotators[name] = (annotator, product)
        return cameras

    def _grab(self, name: str, key: str) -> np.ndarray:
        data = np.asarray(self.annotators[name][0][key].get_data())
        if data.shape[:2] != IMAGE_SIZE_PX[::-1]:
            raise RuntimeError(f'[{name}] {key} 영상이 오지 않습니다 (받은 크기 {data.shape})')
        if key == 'rgb':
            return cv2.cvtColor(data[..., :3].astype(np.uint8), cv2.COLOR_RGB2BGR)
        depth = data.reshape(IMAGE_SIZE_PX[::-1]).astype(np.float32)
        return np.nan_to_num(depth, nan=np.inf, posinf=np.inf)

    def _restore_bottles(self) -> None:
        from pxr import UsdGeom
        for prim in self.changed_bottles:
            UsdGeom.Imageable(prim).GetVisibilityAttr().Clear()
        self.changed_bottles = []

    def _clear_defects(self) -> None:
        with self._session():
            self._restore_bottles()
            usd_utils.remove_prim_if_exists(self.stage, f'{ROOT_PATH}/Defects')

    def _draw_part(self, path: str, matrix: np.ndarray, part, bottle) -> None:
        from pxr import Sdf, UsdGeom, UsdShade, Vt
        mesh = UsdGeom.Mesh.Define(self.stage, path)
        points = Vt.Vec3fArray.FromNumpy(part.points)
        mesh.CreatePointsAttr(points)
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray(part.counts))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(part.indices))
        mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(points))
        mesh.CreateSubdivisionSchemeAttr('none')
        mesh.CreateDoubleSidedAttr(True)
        if part.normals is not None:
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(part.normals))
            mesh.SetNormalsInterpolation('vertex')
        usd_utils.set_matrix_pose(mesh.GetPrim(), matrix)
        if part.rgb is None:
            material, _ = UsdShade.MaterialBindingAPI(bottle).ComputeBoundMaterial()
        else:
            material = usd_utils.make_preview_material(
                self.stage, str(Sdf.Path(path + '_Material')), part.rgb, part.roughness,
                opacity=part.opacity)
        if material:
            usd_utils.bind_material(mesh.GetPrim(), material)

    def _place_defects(self) -> dict:
        from pxr import UsdGeom
        placed = {}
        with self._session():
            for name, matrix in self.tanks.items():
                placed[name] = defects_math.sample_tank_defects(self.rng)
                bottle, base = self.bottles[name], f'{ROOT_PATH}/Defects/{name}'
                for number, defect in enumerate(placed[name]):
                    if defect.class_id == defects_math.CLASS_DENT:
                        mesh = UsdGeom.Mesh(bottle)
                        shell = defects_math.bottle_without_wall(
                            np.asarray(mesh.GetPointsAttr().Get()),
                            list(mesh.GetFaceVertexCountsAttr().Get()),
                            list(mesh.GetFaceVertexIndicesAttr().Get()), defect.face)
                        self._draw_part(f'{base}/Shell', matrix, shell, bottle)
                        self.changed_bottles.append(bottle)
                        mesh.MakeInvisible()
                    for layer, part in enumerate(defect.parts):
                        if defect.class_id == defects_math.CLASS_YELLOWING:
                            # 탱크 원래 색이 어두우면 누래진 곳도 같이 어두워야 자연스럽다
                            part.rgb = tuple(min(a * b, 1.0)
                                             for a, b in zip(part.rgb, self.tints[name]))
                        self._draw_part(f'{base}/D{number}_{layer}', matrix, part, bottle)
                if self.rng.random() < PUDDLE_RATIO:
                    puddle = defects_math.make_floor_puddle(self.rng)
                    self._draw_part(f'{base}/Puddle', matrix, puddle, bottle)
        return placed

    def _save(self, scene: int, camera: str, crops: list) -> None:
        split = 'val' if scene % VAL_EVERY == VAL_EVERY - 1 else 'train'
        for tank, image, lines in crops:
            stem = f'{scene:04d}_{camera}_{tank}'
            dataset = OUTPUT_DIR / 'dataset'
            if not cv2.imwrite(str(dataset / 'images' / split / f'{stem}.jpg'), image,
                               [cv2.IMWRITE_JPEG_QUALITY, 93]):
                raise RuntimeError(f'사진을 저장하지 못했습니다: {stem}')
            (dataset / 'labels' / split / f'{stem}.txt').write_text(
                ''.join(line + '\n' for line in lines), encoding='utf-8')
            self.saved[split] += 1
            for line in lines:
                self.class_counts[int(line.split()[0])] += 1
            if lines and self.previews < PREVIEW_COUNT:
                self.previews += 1
                cv2.imwrite(str(OUTPUT_DIR / 'preview' / f'{stem}.jpg'),
                            defects_math.draw_labels(image, lines))

    def _run(self):
        """전체 순서. yield 한 번이 Isaac 한 프레임이다."""
        # 씬이 다 열리고 재생이 시작된 뒤에 촬영 장치를 만든다
        yield from range(STAGE_READY_FRAMES)
        self.cameras = self._setup_cameras()
        clean = {}
        for scene in range(SCENE_COUNT):
            if scene % SCENES_PER_ENVIRONMENT == 0:
                self._clear_defects()
                self._change_environment()
                yield from range(SETTLE_FRAMES)
                clean = {name: (self._grab(name, 'rgb'),
                                self._grab(name, 'distance_to_image_plane'))
                         for name in self.cameras}
            self._clear_defects()
            placed = self._place_defects()
            yield from range(SETTLE_FRAMES)
            for name, camera in self.cameras.items():
                crops = defects_math.label_view(self._grab(name, 'rgb'), *clean[name], camera,
                                                self.tanks, placed, self.rng, RANDOMIZE)
                self._save(scene, name, crops)
                yield
            self._report(f'배치 {scene + 1}/{SCENE_COUNT} 저장 {self.saved} '
                         f'라벨 [황변, 얼룩, 파손]={self.class_counts}')
            if scene == 0:
                self._send_preview_sheet()

    def _on_update(self, _dt_sec: float) -> None:
        try:
            sim_loop.ensure_playing()                    # 멈춰 있으면 사진이 비어서 온다
            next(self.steps)
        except StopIteration:
            self.stop()
        except Exception:
            self._report('오류로 멈춤\n' + traceback.format_exc()[-2000:])
            self.stop()                                  # 오류가 나도 씬은 원래대로 돌려놓는다
            raise


def start() -> CctvDefectSynth:
    """합성을 시작한다. 이미 돌고 있으면 멈추고 새로 시작한다."""
    import builtins
    previous = getattr(builtins, '_ibc_cctv_synth', None)
    if previous is not None:
        previous.stop()
    builtins._ibc_cctv_synth = CctvDefectSynth()
    return builtins._ibc_cctv_synth


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, Isaac 안이면 바로 실행한다
if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    start()
