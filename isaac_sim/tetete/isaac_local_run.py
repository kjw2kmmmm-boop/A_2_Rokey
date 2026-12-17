"""
[Isaac Sim → Window → Script Editor] Isaac 과 ROS 를 한 PC 에서 돌릴 때 Isaac 안에서 직접 실행한다.

VS Code 원격 통로(8226) 없이 쓰는 방법이다. 순서:
  1) 터미널: python3 ~/A_2_Rokey/isaac_sim/tetete/start_local.py --remote
     ("Run Remotely 하세요" 라고 나오면 아래 2번을 하면 된다)
  2) Isaac Script Editor 에서 File → Open 으로 이 파일을 열고 Run (Ctrl+Enter)
하는 일은 2_run_remotely.py 와 같다. 코드 받을 주소만 같은 PC(127.0.0.1)로 바꿔 실행한다.
"""


def _run_local():  # Script Editor 는 __file__ 이 없을 수 있어 저장소를 차례로 찾는다
    from pathlib import Path

    baked, local = '10.10.0.7:8765', '127.0.0.1:8765'
    candidates = [Path.home() / 'A_2_Rokey', Path.home() / 'a2_merge']
    try:
        candidates.insert(0, Path(__file__).resolve().parents[2])
    except NameError:
        pass
    for repo in candidates:
        source = repo / 'isaac_sim' / 'tetete' / '2_run_remotely.py'
        if source.is_file():
            break
    else:
        raise RuntimeError(f'2_run_remotely.py 를 찾지 못했습니다: {[str(c) for c in candidates]}')
    text = source.read_text(encoding='utf-8')
    if baked not in text:
        raise RuntimeError(f'{source} 에 {baked} 가 없어 주소를 바꾸지 못했습니다')
    print(f'같은 PC 로 실행: {source}')
    exec(compile(text.replace(baked, local), str(source), 'exec'), {'__name__': '__isaac_local__'})


_run_local()
