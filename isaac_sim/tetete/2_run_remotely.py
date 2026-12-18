"""
[VS Code: Isaac Sim VS Code Edition → Run Remotely] PC 2 의 Isaac 에서 실행된다. 리모트로 돌릴 파일은 이것 하나다.

노트북에서 start_all.py --remote 를 먼저 켜 둔다 (--remote 없이 켜면 이 파일도 자동으로 보낸다).
코드 받기 → 공장 씬 열기 → 로봇팔·CCTV·누출·청소 ROS 연결 → 재생. 다시 실행해도 된다.
실행할 때마다 씬을 새로 연다 (로봇 자리, 그리퍼, 도구, 누출이 모두 처음 상태로 돌아간다).
PC 2 에는 ~/leak_response_run 폴더만 만든다.
"""


def run():  # 확장이 globals/locals 를 나눠 실행해도 되게 전부 함수 안에 둔다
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
    import traceback
    import urllib.request

    laptop = 'http://10.10.0.7:8765'
    clean_tool = 'two_tool'     # 'vertical': main 의 세로 청소 (start_all.py --clean-tool 이 바꾼다)
    forklift = False            # True: 팀 지게차를 붙여 Task Manager 가 N_1 → A 를 옮긴다 (start_all.py --forklift)
    base = Path.home() / 'leak_response_run'
    lines = []
    # 사내 프록시 설정이 있어도 유선으로 바로 간다
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def say(text):
        lines.append(str(text))
        print(text)

    def fetch_code():
        try:
            version = opener.open(laptop + '/version', timeout=5).read().decode()
        except OSError as error:
            raise RuntimeError('노트북에서 start_all.py --remote 를 먼저 켜세요') from error
        # 열려 있는 USD 를 덮어쓰면 Isaac 이 죽을 수 있어 내용이 바뀔 때마다 새 폴더를 쓴다
        folder = base / version[:12]
        if folder.is_dir():
            say(f'1) 코드: 이미 있음 {folder}')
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
        say(f'1) 코드: 받음 {folder}')
        return folder

    def stop_previous():
        for name in ('_forklift_full_cycle', '_leak_clean_bridge', '_leak_cleaner', '_leak_scenario', '_leak_valve_sim',
                     '_leak_base_brake', '_demo_pipe_visual'):
            previous = getattr(builtins, name, None)
            setattr(builtins, name, None)
            if previous is not None:
                try:
                    previous.stop()
                except Exception as error:   # 씬이 이미 바뀐 경우. 새로 시작하는 데는 지장 없다
                    say(f'   (전에 켠 {name} 정리 중 오류: {error})')

    def backup_edits(stage):
        # 열려 있던 씬의 저장 안 한 변경은 원본을 건드리지 않고 사본으로 남긴 뒤 씬을 바꾼다
        import time
        target = base / time.strftime('unsaved_%m%d_%H%M%S')
        target.mkdir(parents=True)
        for index, layer in enumerate(stage.GetUsedLayers()):
            if layer.dirty and not layer.Export(str(target / f'{index}_{Path(layer.identifier).stem}.usda')):
                raise RuntimeError(f'저장 안 한 변경을 백업하지 못해 멈췄습니다: {layer.identifier}')
        say(f'   열려 있던 씬의 저장 안 한 변경을 백업함: {target}')

    def open_scene(folder):
        import omni.timeline
        import omni.usd
        # 지게차 시연은 최종 조립 씬만 연다 (forklift_full_cycle._require_demo_scene)
        scene = str(folder / ('isaac_sim/scenes/demo_final.usda' if forklift
                              else 'isaac_sim/scenes/ridgeback_m0609_navigation.usda'))
        context = omni.usd.get_context()
        current = context.get_stage_url() or ''
        mine = current.startswith(str(base))
        if mine:
            # 열린 채로 다시 시작하면 로봇이 전에 있던 자리에 남는데 /odom 만 0 이 되고 주행도 안 된다
            omni.timeline.get_timeline_interface().stop()
            context.close_stage()          # 저장하지 않고 닫는다
        else:
            if context.has_pending_edit() and not mine and not current.startswith('anon:'):
                backup_edits(context.get_stage())
            omni.timeline.get_timeline_interface().stop()
        if not context.open_stage(scene):
            raise RuntimeError(f'씬을 열지 못했습니다: {scene}')
        for layer in context.get_stage().GetUsedLayers():
            if layer.dirty and not layer.anonymous and layer.identifier.startswith(str(base)):
                layer.Reload(True)         # 전에 고친 내용이 메모리에 남아 있으면 파일 내용으로 되돌린다
        if not context.get_stage().GetPrimAtPath('/ridgeback').IsValid():
            raise RuntimeError('씬에 로봇(/ridgeback)이 없습니다')
        say('2) 공장 씬과 로봇: 열림')

    def use_fixed_step():
        # 화면이 느려도 한 프레임에 1/60 초씩만 나가게 한다. 안 하면 청소 동작이 물리보다 앞서간다
        import omni.kit.loop._loop as omni_loop
        runner = omni_loop.acquire_loop_interface()
        runner.set_manual_step_size(1.0 / 60.0)
        runner.set_manual_mode(True)

    def start_parts(folder):
        scripts = folder / 'isaac_sim/scripts'
        assets = folder / 'isaac_sim/assets/contamination'
        os.environ['ISAAC_SCRIPTS_DIR'] = str(scripts)
        sys.path[:] = [p for p in sys.path if not str(p).startswith(str(base))]
        sys.path[:0] = [str(scripts), str(assets)]
        # 전에 읽은 같은 이름의 코드가 남아 있으면 새 코드가 안 쓰인다
        team_forklift = folder / 'isaac_sim/robot/forklift'
        ours = ({p.stem for p in (*scripts.glob('*.py'), *assets.glob('*.py'), *team_forklift.glob('*.py'))}
                | {'isaac_common', 'solvent', 'isaac_sim'})
        for name in [n for n in sys.modules if n.split('.')[0] in ours]:
            del sys.modules[name]
        importlib.invalidate_caches()
        # 스폰 시점부터 팔이 기본 홈 자세(HOME_Q)를 유지하도록 초기각·드라이브 목표 설정
        import math
        import omni.usd
        from pxr import Usd, UsdPhysics
        stage = omni.usd.get_context().get_stage()
        robot = stage.GetPrimAtPath('/ridgeback')
        home_rad = (0.0, -1.571, 2.007, 0.0, 1.309, 0.0)
        targets = {f'joint_{i + 1}': math.degrees(r) for i, r in enumerate(home_rad)}
        for prim in Usd.PrimRange(robot):
            if prim.GetName() in targets and prim.IsA(UsdPhysics.RevoluteJoint):
                deg = targets[prim.GetName()]
                drive = UsdPhysics.DriveAPI.Get(prim, 'angular') or UsdPhysics.DriveAPI.Apply(prim, 'angular')
                drive.CreateTargetPositionAttr().Set(deg)
                state = prim.GetAttribute('state:angular:physics:position')
                if state.IsValid():
                    state.Set(deg)
        say('2-1) 로봇팔 기본 자세: 설정됨')
        # 재생(valve_sim_setup 이 한다) 전에 달아야 한다. 떨어져 있으면 도구의 관절이 로봇을 시작 자리에서 끌어낸다
        if clean_tool == 'vertical':
            say('3) 세로 청소: 두 도구를 달지 않음 (청소할 때 도구 하나를 집는다)')
        else:
            importlib.import_module('two_tool_clean').prepare()
            say('3) 청소 도구 2개: 로봇에 달림')
        if forklift:    # 재생 전에 붙여야 물리에 들어간다
            say('3-1) 팀 지게차: ' + importlib.import_module('forklift_full_cycle').add_forklift(stage, folder))
            # 연결 자세 커플러가 탱크 위 밸브 손잡이를 막았다 (2026-12-18 108). 재생 전에 움직이는 배관 충돌을 끈다
            say('3-2) 배관 충돌: ' + importlib.import_module('demo_pipe_visual').disable_moving_collision(stage))
        builtins._leak_valve_sim = importlib.import_module('valve_sim_setup').start()
        say('4) 로봇팔·밸브 연결: 켜짐')
        builtins._leak_base_brake = importlib.import_module('base_brake').start()   # 밸브를 돌릴 때 차체가 밀리지 않게
        say('4-1) 멈춘 차체 고정: 켜짐')
        importlib.import_module('cctv_ros2_bridge')     # import 하면 바로 시작한다
        say('5) CCTV 4대: 켜짐')
        importlib.import_module('leak_scenario')        # import 하면 바로 시작한다
        say('6) 누출 만들기: 켜짐')
        if clean_tool == 'vertical':
            importlib.import_module('leak_clean_bridge_vertical')    # import 하면 바로 시작한다
            say('7) 세로 청소 연결: 켜짐')
        else:
            importlib.import_module('leak_clean_bridge')    # import 하면 바로 시작한다
            say('7) 두 도구 청소 연결: 켜짐')
        # 로봇 에셋에 같이 저장된 안 쓰는 렌더 통로(라이다·손목 카메라 중복)를 실행 중에만 끈다. 에셋 파일은 그대로
        say('8) ' + importlib.import_module('render_cleanup').start(stage))
        if forklift:
            importlib.import_module('forklift_full_cycle').start(folder)
            say('9) 팀 지게차 Task 연결: 재생 뒤 붙이는 중 (결과는 Isaac 콘솔 [지게차])')
            # 가짜 시설은 배관을 움직이지 않는다. 시설 상태대로 A/B 배관을 화면에서만 움직인다 (표시 전용)
            importlib.import_module('demo_pipe_visual').start()
            say('10) 배관 표시: A/B 스윙 배관이 연결·접기 상태를 따라 움직임')

    say(f'PC {socket.gethostname()}, ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}')
    try:
        folder = fetch_code()
        stop_previous()
        open_scene(folder)
        use_fixed_step()
        start_parts(folder)
        say('준비 완료')
    except Exception:
        say('실패\n' + traceback.format_exc()[-3000:])
    try:
        opener.open(laptop + '/report', data='\n'.join(lines).encode(), timeout=5).read()
    except OSError as error:
        print(f'노트북(10.10.0.7:8765)에 연결하지 못했습니다: {error}')


run()
