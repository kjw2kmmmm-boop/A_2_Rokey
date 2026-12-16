"""
창 없는 Isaac 에서 누출 대응을 한 번 돌리고 두 방향에서 찍어 노트북으로 보낸다.

    <Isaac 폴더>/python.sh leak_clean_headless.py --laptop http://10.10.0.7:8765 --out <폴더> --mode full

이미 켜 둔 Isaac 창과는 다른 프로세스다. 씬 파일은 저장하지 않는다. 노트북 서버가 꺼지면 스스로 끝난다.
--mode
  full   로봇·CCTV·누출을 ROS 에 연결해 두고 찍기만 한다. 감지~재확인은 노트북의 ROS 노드가 시킨다.
         노트북이 /sim/headless_finish 를 보내면 끝난다
  clean  이 스크립트가 청소(집기 → 닦기 → 반납)만 시킨다. 주행·비전·ROS 통신은 시험하지 않는다
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback
from types import SimpleNamespace
import urllib.request

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'assets' / 'contamination')]
from isaac_common.app import open_stage, start_simulation_app  # noqa: E402

SCENE = HERE.parent / 'scenes' / 'ridgeback_m0609_navigation.usda'
LEAK_XY = (2.1, 6.0)                          # 로봇 시작 위치(1, 6)에서 정면 1.1 m
DIAMETER_M = 0.30
AREA = [1.04, -0.145, 1.16, 0.145]            # 위 누출에 대한 head_center_area 결과 (base_link, m)
HOME_Q = [0.0, -1.571, 2.007, 0.0, 1.309, 0.0]   # amr_control.yaml home_joints_rad
STEP_SEC = 1.0 / 60.0                         # 한 프레임에 나가는 시뮬레이션 시간
HOME_SEC, SETTLE_SEC, END_SEC = 4.0, 1.0, 2.0      # 시뮬레이션 시간
# 카메라 (위치, 보는 점). 로봇을 따라가는 화면은 base_link 기준, 나머지는 월드 기준 m
FIXED_VIEWS = {'clean': ((2.9, 4.2, 1.9), (1.35, 5.95, 0.5)),
               'full': ((6.8, 3.4, 2.4), (4.3, 4.7, 0.4))}  # 북쪽 2번 탱크 앞 누출 자리 (4.8, 5.0)
FOLLOW_VIEW = ((-0.9, -1.7, 2.1), (0.5, 0.0, 0.6))
VIEW_SIZE_PX = (640, 480)
FRAME_PERIOD_SEC = {'clean': 0.1, 'full': 0.2}              # 시뮬레이션 시간. 10 fps 로 재생하면 full 은 2배속
WALL_LIMIT_SEC = {'clean': 1800.0, 'full': 3600.0}
FINISH_TOPIC = '/sim/headless_finish'                       # tetete/5_laptop_full_run.py 와 같다
CHECK_LAPTOP_SEC = 10.0


class Laptop:
    """노트북 서버에 글과 영상을 보낸다."""

    def __init__(self, url: str):
        """사내 프록시 설정이 있어도 유선으로 바로 간다."""
        self.url = url
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self._checked_sec = time.monotonic()
        self._missed = 0

    def say(self, text: str) -> None:
        """진행 상황 한 줄."""
        print(f'[창 없는 시험] {text}', flush=True)
        try:
            self._opener.open(self.url + '/report', data=text.encode()[-90_000:], timeout=5).read()
        except OSError as error:
            print(f'노트북에 보내지 못함: {error}', flush=True)

    def check_alive(self) -> None:
        """서버가 꺼졌으면 (사용자가 Ctrl+C) RuntimeError."""
        if time.monotonic() - self._checked_sec < CHECK_LAPTOP_SEC:
            return
        self._checked_sec = time.monotonic()
        try:
            self._opener.open(self.url + '/version', timeout=2).read()
            self._missed = 0
        except OSError as error:
            self._missed += 1
            if self._missed >= 3:
                raise RuntimeError('노트북 서버가 꺼져 시험을 끝냄') from error

    def send_video(self, path: Path) -> None:
        """MJPEG 파일을 보낸다."""
        self._opener.open(self.url + '/video', data=path.read_bytes(), timeout=120).read()


class Recorder:
    """두 카메라 화면을 옆으로 붙여 MJPEG 로 쌓는다."""

    def __init__(self, stage, path: Path, mode: str, base_world):
        """카메라를 만들고 파일을 연다. base_world(): 지금 차체 월드 4x4."""
        import omni.replicator.core as rep
        from pxr import UsdGeom
        self.annotators, self.next_sec = [], 0.0
        self.period_sec, self.base_world = FRAME_PERIOD_SEC[mode], base_world
        poses = {}
        for name in ('Fixed', 'Follow'):
            camera = UsdGeom.Camera.Define(stage, f'/World/HeadlessCamera{name}')
            camera.CreateFocalLengthAttr(18.0)
            poses[name] = camera.AddTransformOp()
            annotator = rep.AnnotatorRegistry.get_annotator('rgb')
            # 그리기를 껐다 켜면 조명 계산이 흔들려 CCTV 화면까지 어두워진 적이 있다. 계속 그린다
            annotator.attach([rep.create.render_product(str(camera.GetPath()), VIEW_SIZE_PX)])
            self.annotators.append(annotator)
        self._look(poses['Fixed'], *FIXED_VIEWS[mode])
        self.follow = poses['Follow']
        self._follow_robot()
        self.file = path.open('wb')

    @staticmethod
    def _look(pose, eye, target) -> None:
        from pxr import Gf
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, target)),
                                       Gf.Vec3d(0, 0, 1))
        pose.Set(view.GetInverse())

    def _follow_robot(self) -> None:
        base = self.base_world()
        self._look(self.follow, *[(base @ [*point, 1.0])[:3] for point in FOLLOW_VIEW])

    def update(self, sim_sec: float) -> None:
        """정한 시뮬레이션 시간마다 한 장."""
        if sim_sec < self.next_sec:
            return
        import numpy as np
        from PIL import Image
        images = [np.asarray(a.get_data()) for a in self.annotators]
        if any(image.ndim != 3 for image in images):
            return                                        # 아직 첫 화면이 안 그려짐
        self.next_sec = sim_sec + self.period_sec
        self._follow_robot()
        Image.fromarray(np.concatenate([i[:, :, :3] for i in images], axis=1).astype(np.uint8)
                        ).save(self.file, 'JPEG', quality=75)


def use_fixed_step() -> None:
    """느려도 프레임마다 STEP_SEC 만 나가게 한다. 안 하면 매 프레임 코드가 실제 시간만큼 앞서간다."""
    import omni.kit.loop._loop as omni_loop
    runner = omni_loop.acquire_loop_interface()
    runner.set_manual_step_size(STEP_SEC)
    runner.set_manual_mode(True)


def run(app, laptop: Laptop, video: Path, mode: str) -> str:
    """한 번 돌리고 결과 문장을 돌려준다."""
    open_stage(str(SCENE), app)
    import builtins
    import omni.timeline
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    laptop.say('1/4 씬 열림')
    import two_tool_clean
    two_tool_clean.prepare()          # 재생 전에 도구를 로봇에 단다
    if mode == 'full':
        import valve_sim_setup
        builtins._leak_valve_sim = valve_sim_setup.start()
        import cctv_ros2_bridge  # noqa: F401
    import leak_scenario  # noqa: F401 - import 하면 바로 시작한다
    import leak_clean_bridge  # noqa: F401
    from isaac_common import physics_utils, sim_loop
    from pxr import UsdPhysics
    scenario, bridge = builtins._leak_scenario, builtins._leak_clean_bridge
    recorder = Recorder(stage, video, mode, bridge._base_world)
    timeline = omni.timeline.get_timeline_interface()
    use_fixed_step()
    sim_loop.ensure_playing()
    began = time.monotonic()
    # 타임라인의 현재 시간은 이 씬에서 0 에 머물러 쓸 수 없다. 재생 중에 지나간 프레임으로 센다
    sim_sec = 0.0

    def step() -> None:
        nonlocal sim_sec
        if time.monotonic() - began > WALL_LIMIT_SEC[mode]:
            raise RuntimeError(f'{WALL_LIMIT_SEC[mode] / 60:.0f}분 안에 끝나지 않음')
        laptop.check_alive()
        app.update()
        if timeline.is_playing():
            sim_sec += STEP_SEC
            recorder.update(sim_sec)

    def wait(seconds: float) -> None:
        end = sim_sec + seconds
        while sim_sec < end:
            step()

    def watch_ros_run() -> str:
        from std_msgs.msg import String
        finished = []
        scenario.node.create_subscription(String, FINISH_TOPIC, finished.append, 10)
        laptop.say('2/4 ROS 연결 준비 완료')
        shown, report_sec = '', time.monotonic()
        while not finished:
            if not (bridge.loop.running and scenario.loop.running):
                raise RuntimeError('누출 또는 청소 연결이 멈춤 (Isaac 로그 확인)')
            segment = getattr(bridge.cleaner, 'segment_name', None) or bridge.stage_name
            if segment != shown or time.monotonic() - report_sec > 60.0:
                shown, report_sec = segment, time.monotonic()
                laptop.say(f'3/4 Isaac 청소 단계 {shown} (시뮬레이션 {sim_sec:.0f}'
                           f'초, 실제 {time.monotonic() - began:.0f}초)')
            step()
        wait(END_SEC)
        return f'결과: {finished[-1].data}\n마지막 청소 상태: {bridge.stage_name} {bridge.message}'

    try:
        if mode == 'full':
            return watch_ros_run()
        wait(SETTLE_SEC)
        root = stage.GetPrimAtPath(bridge.demo.ROBOT_ROOT)
        joints = bridge.demo.arts.require_joints(root, [f'joint_{i}' for i in range(1, 7)],
                                                 UsdPhysics.RevoluteJoint)
        joints = [joints[f'joint_{i}'] for i in range(1, 7)]
        first = [math.radians(UsdPhysics.DriveAPI(j, 'angular').GetTargetPositionAttr().Get() or 0.0)
                 for j in joints]
        start = sim_sec
        ratio = 0.0
        while ratio < 1.0:
            ratio = min(1.0, (sim_sec - start) / HOME_SEC)
            for joint, a, b in zip(joints, first, HOME_Q):
                physics_utils.set_revolute_target_rad(joint, a + (b - a) * ratio)
            step()
        wait(SETTLE_SEC)
        scenario._on_command(SimpleNamespace(data=json.dumps({
            'id': None, 'action': 'spawn', 'x': LEAK_XY[0], 'y': LEAK_XY[1],
            'diameter_m': DIAMETER_M})))
        if scenario.controller is None:
            raise RuntimeError('누출을 만들지 못함')
        while scenario.growing:
            step()
        area_before = scenario._size()[1]
        laptop.say(f'2/4 팔 접음, 누출 만듦 (지름 {scenario._size()[0]:.2f} m)')
        command = SimpleNamespace(data=json.dumps(
            {'id': 'headless', 'action': 'start', 'area': AREA, 'start_q': HOME_Q}))
        shown = ''
        while bridge.stage_name not in (leak_clean_bridge.DONE, leak_clean_bridge.FAILED):
            if not bridge.loop.running:
                raise RuntimeError('청소 연결이 멈춤 (Isaac 로그 확인)')
            bridge._on_command(command)
            segment = getattr(bridge.cleaner, 'segment_name', None) or bridge.stage_name
            if segment != shown:
                shown = segment
                laptop.say(f'3/4 {shown} (시뮬레이션 {sim_sec:.0f}초, '
                           f'실제 {time.monotonic() - began:.0f}초)')
            step()
        wait(END_SEC)
        left = scenario._size()[1] if scenario.controller is not None else 0.0
        success = bridge.stage_name == leak_clean_bridge.DONE
        return (f'결과: {"성공" if success else "실패"} - {bridge.message}\n'
                f'누출 넓이 {area_before:.4f} → {left:.4f} m2')
    finally:
        recorder.file.close()


def check_ros_bridge(app, log: Path) -> None:
    """ROS 2 확장이 실제로 켜졌는지 본다. 꺼졌으면 환경과 로그의 ROS 줄을 담아 RuntimeError."""
    import omni.graph.core as og
    import omni.kit.app
    for _ in range(10):
        app.update()
    manager = omni.kit.app.get_app().get_extension_manager()
    if (manager.is_extension_enabled('isaacsim.ros2.bridge')
            and og.get_node_type('isaacsim.ros2.bridge.ROS2Context').is_valid()):
        return
    names = ('ROS_DISTRO', 'RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'LD_LIBRARY_PATH')
    lines = [f'{name}={os.environ.get(name)}' for name in names]
    if log.is_file():
        lines += [line for line in log.read_text(errors='replace').splitlines()
                  if 'ros' in line.lower()][-25:]
    raise RuntimeError('ROS 2 확장이 켜지지 않음\n' + '\n'.join(lines))


def main() -> None:
    """시험하고, 실패해도 그때까지의 영상과 이유를 보낸다."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--laptop', required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mode', choices=['full', 'clean'], default='full')
    args, _ = parser.parse_known_args()
    args.out.mkdir(parents=True, exist_ok=True)
    laptop, video = Laptop(args.laptop), args.out / 'clean.mjpeg'
    video.unlink(missing_ok=True)
    laptop.say('0/4 창 없는 Isaac 을 켜는 중 (몇 분 걸릴 수 있음)')
    app = None
    try:
        app = start_simulation_app(headless=True, extensions=['isaacsim.ros2.bridge'])
        check_ros_bridge(app, args.out / 'isaac.log')
        laptop.say(run(app, laptop, video, args.mode))
    except Exception:  # noqa: B902 - 창이 없어 이유를 노트북에 남겨야 한다
        laptop.say('결과: 오류\n' + traceback.format_exc()[-4000:])
    finally:
        try:
            laptop.send_video(video) if video.is_file() and video.stat().st_size else laptop.say(
                '4/4 끝 (찍은 영상 없음)')
        except OSError as error:
            print(f'영상을 보내지 못함: {error} ({video})', flush=True)
        if app is not None:
            app.close()


if __name__ == '__main__':
    main()
