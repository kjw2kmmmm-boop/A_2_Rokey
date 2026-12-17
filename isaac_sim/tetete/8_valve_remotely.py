"""
PC 2 의 Isaac 에서 밸브 단독 시험 씬을 준비한다. 노트북의 valve_test.py 가 보낸다 (직접 누르지 않는다).

코드 받기 → 창고 씬 새로 열기 → 탱크·로봇 배치, 밸브 초기 상태 → 로봇팔·밸브 ROS 연결 → 재생.
열려 있던 씬의 저장 안 한 변경은 PC 2 ~/leak_response_run 에 백업한다.
"""


def run():  # 확장이 globals/locals 를 나눠 실행해도 되게 전부 함수 안에 둔다
    settings = {}      # valve_test.py 가 채운다: tank, tank_pose, robot_pose, start_deg

    import builtins
    import hashlib
    import importlib
    import io
    import os
    from pathlib import Path
    import shutil
    import socket
    import sys
    import tarfile
    import tempfile
    import time
    import traceback
    import urllib.request

    laptop = 'http://10.10.0.7:8765'
    base = Path.home() / 'leak_response_run'
    lines = []
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def say(text):
        lines.append(str(text))
        print(text)

    def fetch_code():
        version = opener.open(laptop + '/version', timeout=5).read().decode()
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
        for name in ('_two_tool_clean', '_ibc_cctv_synth', '_leak_clean_bridge', '_leak_cleaner', '_leak_scenario',
                     '_leak_valve_sim', '_leak_base_brake'):
            previous = getattr(builtins, name, None)
            setattr(builtins, name, None)
            if previous is not None:
                try:
                    previous.stop()
                except Exception as error:   # 씬이 이미 바뀐 경우. 새로 시작하는 데는 지장 없다
                    say(f'   (전에 켠 {name} 정리 중 오류: {error})')

    def open_scene(folder):
        import omni.timeline
        import omni.usd
        context = omni.usd.get_context()
        omni.timeline.get_timeline_interface().stop()
        current = context.get_stage_url() or ''
        if current.startswith(str(base)):
            context.close_stage()          # 저장하지 않고 닫는다 (로봇이 전에 있던 자리에 남지 않게)
        elif context.has_pending_edit() and not current.startswith('anon:'):
            target = base / time.strftime('unsaved_%m%d_%H%M%S')
            target.mkdir(parents=True)
            for index, layer in enumerate(context.get_stage().GetUsedLayers()):
                name = f'{index}_{Path(layer.identifier).stem}.usda'
                if layer.dirty and not layer.Export(str(target / name)):
                    raise RuntimeError(f'저장 안 한 변경을 백업하지 못해 멈췄습니다: {layer.identifier}')
            say(f'   열려 있던 씬의 저장 안 한 변경을 백업함: {target}')
        scene = str(folder / 'isaac_sim/scenes/ridgeback_m0609_navigation.usda')
        if not context.open_stage(scene):
            raise RuntimeError(f'씬을 열지 못했습니다: {scene}')
        stage = context.get_stage()
        for layer in stage.GetUsedLayers():
            if layer.dirty and not layer.anonymous and layer.identifier.startswith(str(base)):
                layer.Reload(True)         # 전에 고친 내용이 메모리에 남아 있으면 파일 내용으로 되돌린다
        return stage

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
        # 화면이 느려도 한 프레임에 1/60 초씩만 나가게 한다 (2_run_remotely.py 와 같게)
        import omni.kit.loop._loop as omni_loop
        runner = omni_loop.acquire_loop_interface()
        runner.set_manual_step_size(1.0 / 60.0)
        runner.set_manual_mode(True)

    say(f'PC {socket.gethostname()}, ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}')
    try:
        if not settings:
            raise RuntimeError('이 파일은 노트북의 valve_test.py 가 보냅니다. 직접 실행하지 마세요')
        folder = fetch_code()
        say(f'1) 코드: {folder}')
        stop_previous()
        stage = open_scene(folder)
        use_scripts(folder)
        use_fixed_step()
        scene = importlib.import_module('valve_test_scene')
        scene.move_tank(stage, settings['tank'], settings['tank_pose'])
        scene.place_robot(stage, *settings['robot_pose'])
        say(f'2) 탱크 {settings["tank"]} → {settings["tank_pose"]}, 로봇 → {settings["robot_pose"]}')
        # 실제 풀사이클과 같은 로봇이 되게 청소 도구도 단다 (재생 전에 달아야 한다)
        importlib.import_module('two_tool_clean').prepare()
        say('3) 청소 도구 2개: 로봇에 달림')
        if scene.ensure_clock(stage):
            say('   /clock 발행을 추가함')
        builtins._leak_valve_sim = scene.start_valves(settings['tank'], settings['tank_pose'], settings['start_deg'])
        builtins._leak_base_brake = importlib.import_module('base_brake').start()
        say(f'4) 밸브 시작 각도: {settings["start_deg"]}')
        say('준비 완료')
    except Exception:
        say('실패\n' + traceback.format_exc()[-3000:])
    try:
        opener.open(laptop + '/report', data='\n'.join(lines).encode(), timeout=5).read()
    except OSError as error:
        print(f'노트북(10.10.0.7:8765)에 연결하지 못했습니다: {error}')


run()
