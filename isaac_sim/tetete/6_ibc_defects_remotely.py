"""
[VS Code: Isaac Sim VS Code Edition → Run Remotely] IBC 탱크 불량 작업을 PC 2 의 Isaac 에서 실행한다.

순서
  1) 노트북 터미널: python3 ~/a2_merge/isaac_sim/tetete/1_laptop_serve_code.py   (끝날 때까지 켜 둔다)
  2) 아래 MODE 를 고르고 이 파일에서 Run Remotely

MODE
  'show'     창고 탱크 4개를 불량 에셋으로 바꾸고 CCTV 4대 영상을 ROS 로 내보낸다 (눈으로 보기, 학습한 모델 확인)
  'dataset'  YOLO 학습 사진을 만든다. 첫 배치의 라벨 그림과 마지막 zip 이 노트북 ~/ibc_cctv_received 로 온다

창고 씬(solvent_warehouse.usda)을 새로 연다. 열려 있던 씬의 저장 안 한 변경은 PC 2 ~/leak_response_run 에 백업한다.
"""


def run():  # 확장이 globals/locals 를 나눠 실행해도 되게 전부 함수 안에 둔다
    mode = 'show'          # 'show' 또는 'dataset'
    scenes = 3             # dataset 배치 수. 먼저 3 으로 라벨을 확인하고, 괜찮으면 120 (사진 약 4,000장)
    randomize = True       # 조명·탱크 색·CCTV 각도·화질 랜덤화. 전후 점수를 비교할 때만 False

    import hashlib
    import importlib
    import io
    import os
    from pathlib import Path
    import shutil
    import sys
    import tarfile
    import tempfile
    import time
    import traceback
    import urllib.request

    laptops = ('http://10.10.0.7:8765', 'http://127.0.0.1:8765')   # 두 대 구성, 한 대 구성
    base = Path.home() / 'leak_response_run'
    lines = []
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def say(text):
        lines.append(str(text))
        print(text)

    def find_laptop():
        for address in laptops:
            try:
                return address, opener.open(address + '/version', timeout=3).read().decode()
            except OSError:
                continue
        raise RuntimeError('노트북에서 1_laptop_serve_code.py 를 먼저 켜세요')

    def fetch_code(laptop, version):
        # 열려 있는 USD 를 덮어쓰면 Isaac 이 죽을 수 있어 내용이 바뀔 때마다 새 폴더를 쓴다
        folder = base / version[:12]
        if folder.is_dir():
            return folder
        data = opener.open(laptop + '/code.tar', timeout=60).read()
        if hashlib.sha256(data).hexdigest() != version:
            raise RuntimeError('코드가 덜 받아졌습니다. 다시 실행하세요')
        base.mkdir(exist_ok=True)
        temporary = tempfile.mkdtemp(dir=base)
        try:
            with tarfile.open(fileobj=io.BytesIO(data)) as tar:
                tar.extractall(temporary, filter='data')
            os.rename(temporary, folder)
        finally:
            shutil.rmtree(temporary, ignore_errors=True)
        return folder

    def stop_previous():
        import builtins
        for name in ('_ibc_cctv_synth', '_leak_clean_bridge', '_leak_scenario', '_leak_valve_sim'):
            previous = getattr(builtins, name, None)
            setattr(builtins, name, None)
            if previous is not None:
                try:
                    previous.stop()
                except Exception as error:   # 씬이 이미 바뀐 경우. 새로 시작하는 데는 지장 없다
                    say(f'(전에 켠 {name} 정리 중 오류: {error})')

    def open_scene(folder):
        import omni.timeline
        import omni.usd
        context = omni.usd.get_context()
        omni.timeline.get_timeline_interface().stop()
        current = context.get_stage_url() or ''
        if context.has_pending_edit() and not current.startswith((str(base), 'anon:')):
            target = base / time.strftime('unsaved_%m%d_%H%M%S')
            target.mkdir(parents=True)
            for index, layer in enumerate(context.get_stage().GetUsedLayers()):
                name = f'{index}_{Path(layer.identifier).stem}.usda'
                if layer.dirty and not layer.Export(str(target / name)):
                    raise RuntimeError(f'저장 안 한 변경을 백업하지 못해 멈췄습니다: {layer.identifier}')
            say(f'열려 있던 씬의 저장 안 한 변경을 백업함: {target}')
        scene = str(folder / 'isaac_sim/scenes/solvent_warehouse.usda')
        if not context.open_stage(scene):
            raise RuntimeError(f'씬을 열지 못했습니다: {scene}')

    def use_scripts(folder):
        scripts = folder / 'isaac_sim/scripts'
        os.environ['ISAAC_SCRIPTS_DIR'] = str(scripts)
        sys.path[:] = [p for p in sys.path if not str(p).startswith(str(base))]
        sys.path.insert(0, str(scripts))
        # 전에 읽은 같은 이름의 코드가 남아 있으면 새 코드가 안 쓰인다
        ours = {p.stem for p in scripts.glob('*.py')} | {'isaac_common'}
        for name in [n for n in sys.modules if n.split('.')[0] in ours]:
            del sys.modules[name]
        importlib.invalidate_caches()

    laptop = None
    try:
        if mode not in ('show', 'dataset'):
            raise RuntimeError(f"mode 는 'show' 나 'dataset' 이어야 합니다: {mode}")
        laptop, version = find_laptop()
        folder = fetch_code(laptop, version)
        stop_previous()
        open_scene(folder)
        use_scripts(folder)
        if mode == 'show':
            import omni.timeline
            importlib.import_module('ibc_defect_show').show(folder / 'isaac_sim')
            importlib.import_module('cctv_ros2_bridge')          # import 하면 바로 시작한다
            omni.timeline.get_timeline_interface().play()
            say('불량 탱크: North_2 얼룩, North_4 황변, South_3 파손, South_1 세 가지 모두. CCTV 4대 켜짐')
        else:
            os.environ['IBC_SYNTH_SCENES'] = str(scenes)
            os.environ['IBC_SYNTH_RANDOMIZE'] = '1' if randomize else '0'
            os.environ['IBC_SYNTH_UPLOAD_URL'] = laptop
            importlib.import_module('ibc_defect_cctv_synth')     # import 하면 바로 시작한다
            say(f'학습 사진 만들기 시작: 배치 {scenes}번. 재생은 스스로 켜고 끕니다. ■ Stop 은 누르지 마세요')
    except Exception:
        say('실패\n' + traceback.format_exc()[-3000:])
    if laptop:
        try:
            opener.open(laptop + '/report', data='\n'.join(lines).encode(), timeout=5).read()
        except OSError as error:
            print(f'노트북에 결과를 보내지 못했습니다: {error}')


run()
