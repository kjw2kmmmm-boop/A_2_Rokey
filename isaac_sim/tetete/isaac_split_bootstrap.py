"""GPU PC 1 전용. Isaac Sim의 python.sh가 이 파일을 실행한다."""
import os
from pathlib import Path
import threading
import time
import urllib.request


def watch_controller(lost: threading.Event) -> None:
    """GPU PC 2 종료 또는 SSH 터널 단절 시 이 실행에서 켠 Isaac을 닫는다."""
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    url = os.environ['ROKEY_CODE_URL'] + '/version'
    failures = 0
    while failures < 3:
        try:
            with opener.open(url, timeout=2):
                failures = 0
        except OSError:
            failures += 1
        if failures < 3:
            time.sleep(2)
    lost.set()


def main() -> None:
    from isaacsim import SimulationApp

    lost = threading.Event()
    threading.Thread(target=watch_controller, args=(lost,), daemon=True).start()
    app = SimulationApp({'headless': True})
    try:
        source = Path(__file__).with_name('scenario.py')
        if not lost.is_set():
            exec(compile(source.read_bytes(), str(source), 'exec'), {})
        start, frames = time.monotonic(), 0
        while app.is_running() and not lost.is_set():
            app.update()
            frames += 1
            now = time.monotonic()
            if now - start >= 10:
                print(f'[Isaac] Kit update rate {frames / (now - start):.1f} Hz', flush=True)
                start, frames = now, 0
    finally:
        app.close()


if __name__ == '__main__':
    main()
