"""
[VS Code: Isaac Sim VS Code Edition → Run Remotely] 두 도구 바닥 청소 동작만 PC 2 의 Isaac 에서 실행한다.

로봇이 이미 누출 앞에 와 있다고 보고 바로 청소한다 (주행·누출 확인 없음).
순서
  1) 노트북 터미널: python3 ~/a2_merge/isaac_sim/tetete/1_laptop_serve_code.py   (끝날 때까지 켜 둔다)
  2) 아래 diameter_m 을 고르고 이 파일에서 Run Remotely

공장 씬을 새로 연다. 열려 있던 씬의 저장 안 한 변경은 PC 2 ~/leak_response_run 에 백업한다.
진행 상황은 Isaac 콘솔의 [두 도구] 줄에 나온다. 끝나면 DONE, 멈추면 FAILED 와 이유.
"""


def run():  # 확장이 globals/locals 를 나눠 실행해도 되게 전부 함수 안에 둔다
    diameter_m = 0.65      # 누출 지름 0.50 ~ 0.80 m
    robot_xy = (3.0, 3.5)  # 로봇을 세울 곳 (월드 m, +x 를 봄). 앞 1.7 m 가 비어 있어야 한다: 탱크 사이 통로 가운데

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
        for name in ('_two_tool_clean', '_ibc_cctv_synth', '_leak_clean_bridge', '_leak_scenario', '_leak_valve_sim'):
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
        scene = str(folder / 'isaac_sim/scenes/ridgeback_m0609_navigation.usda')
        if not context.open_stage(scene):
            raise RuntimeError(f'씬을 열지 못했습니다: {scene}')
        from pxr import Gf
        stage = context.get_stage()
        for layer in stage.GetUsedLayers():
            if layer.dirty and not layer.anonymous and layer.identifier.startswith(str(base)):
                layer.Reload(True)         # 전에 고친 내용이 메모리에 남아 있으면 파일 내용으로 되돌린다
        place = stage.GetPrimAtPath('/ridgeback').GetAttribute('xformOp:translate')
        place.Set(Gf.Vec3d(*robot_xy, place.Get()[2]))

    def use_scripts(folder):
        scripts = folder / 'isaac_sim/scripts'
        os.environ['ISAAC_SCRIPTS_DIR'] = str(scripts)
        sys.path[:] = [p for p in sys.path if not str(p).startswith(str(base))]
        sys.path.insert(0, str(scripts))
        # 전에 읽은 같은 이름의 코드가 남아 있으면 새 코드가 안 쓰인다
        ours = {p.stem for p in scripts.glob('*.py')} | {'isaac_common', 'solvent'}
        for name in [n for n in sys.modules if n.split('.')[0] in ours]:
            del sys.modules[name]
        importlib.invalidate_caches()

    def use_fixed_step():
        # 화면이 느려도 한 프레임에 1/60 초씩만 나가게 한다. 안 하면 청소 동작이 물리보다 앞서간다
        import omni.kit.loop._loop as omni_loop
        runner = omni_loop.acquire_loop_interface()
        runner.set_manual_step_size(1.0 / 60.0)
        runner.set_manual_mode(True)

    laptop = None
    try:
        laptop, version = find_laptop()
        folder = fetch_code(laptop, version)
        stop_previous()
        open_scene(folder)
        use_scripts(folder)
        use_fixed_step()
        import builtins
        builtins._two_tool_clean = importlib.import_module('two_tool_clean').start(diameter_m)
        say(f'두 도구 청소 시작: 누출 지름 {diameter_m} m. 경로 계산 1~3분 뒤 움직입니다 (Isaac 콘솔 확인)')
    except Exception:
        say('실패\n' + traceback.format_exc()[-3000:])
    if laptop:
        try:
            opener.open(laptop + '/report', data='\n'.join(lines).encode(), timeout=5).read()
        except OSError as error:
            print(f'노트북에 결과를 보내지 못했습니다: {error}')


run()
