"""
[노트북 터미널에서 실행] PC 2 의 Isaac 이 우리 코드를 받아 갈 수 있게 유선으로 내준다.

    python3 1_laptop_serve_code.py

~/a2_merge 의 isaac_sim 과 valves.yaml 만 묶는다 (커밋 안 한 파일 포함, .gitignore 파일 제외).
PC 2 에서 실행한 결과도 이 터미널에 나온다. 끝낼 때는 Ctrl+C.
4_background_run.py 가 보낸 영상은 ~/leak_clean_videos 에 mp4 로 저장한다 (--until-video: 영상을 받으면 끝낸다).
6_ibc_defects_remotely.py 가 보낸 학습 사진은 ~/ibc_cctv_received 에 저장한다.
"""
import argparse
import hashlib
import io
import subprocess
import tarfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PATHS = ['isaac_sim', 'src/solvent/config/valves.yaml', 'src/solvent/solvent/__init__.py', 'src/solvent/solvent/arm',
         # 지게차 통합(forklift_full_cycle.py): 팀 지게차 연결이 Task Manager 모듈·칸 설정을 쓴다
         'src/solvent/solvent/common', 'src/solvent/solvent/facility', 'src/solvent/solvent/task_manager',
         'src/solvent/config/facility_slots_team_trial.yaml']
MAX_REPORT_BYTES = 100_000
MAX_VIDEO_BYTES = 1_000_000_000
VIDEO_DIR = Path.home() / 'leak_clean_videos'
DATASET_DIR = Path.home() / 'ibc_cctv_received'
DATASET_FILES = ('preview_sheet.jpg', 'ibc_cctv_dataset.zip')
MAX_DATASET_BYTES = 4_000_000_000
VIDEO_FPS = 10                    # leak_clean_headless.py FRAME_PERIOD_SEC 와 같게


def make_bundle(repo: Path) -> bytes:
    """저장소에서 필요한 파일만 tar 로 묶는다 (내용이 같으면 결과도 같다)."""
    listed = subprocess.run(['git', 'ls-files', '-coz', '--exclude-standard', '--', *PATHS],
                            cwd=repo, check=True, capture_output=True).stdout.decode()
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w') as tar:
        for name in sorted(set(filter(None, listed.split('\0')))):
            path = repo / name
            if path.is_file() and not path.is_symlink():
                info = tarfile.TarInfo(name)
                info.size = path.stat().st_size
                with path.open('rb') as file:
                    tar.addfile(info, file)
    return buffer.getvalue()


def save_video(data: bytes, folder: Path = VIDEO_DIR) -> Path:
    """MJPEG 을 mp4 로 바꿔 저장한다."""
    folder.mkdir(exist_ok=True)
    path = folder / time.strftime('clean_%m%d_%H%M%S.mp4')
    subprocess.run(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'mjpeg', '-framerate',
                    str(VIDEO_FPS), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', str(path)],
                   input=data, check=True)
    return path


def make_handler(bundle: bytes, got_video: threading.Event) -> type:
    """GET /version, GET /code.tar, POST /report, POST /video, POST /dataset/<파일> 만 받는 처리기."""
    version = hashlib.sha256(bundle).hexdigest().encode()

    class Handler(BaseHTTPRequestHandler):
        def _reply(self, status: int, body: bytes = b'') -> None:
            self.send_response(status)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _save_dataset(self, name: str, size: int) -> None:
            # 끝까지 받은 뒤에만 이름을 바꿔, 끊긴 파일이 완성본처럼 남지 않게 한다
            DATASET_DIR.mkdir(exist_ok=True)
            partial, left = DATASET_DIR / f'{name}.part', size
            with partial.open('wb') as file:
                while left:
                    chunk = self.rfile.read(min(left, 1 << 20))
                    if not chunk:
                        raise ConnectionError(f'{name} 이 덜 받아졌습니다')
                    file.write(chunk)
                    left -= len(chunk)
            partial.replace(DATASET_DIR / name)
            self._reply(200)
            print(f'\n===== 저장: {DATASET_DIR / name} ({size / 1e6:.1f} MB) =====\n', flush=True)

        def do_GET(self) -> None:  # noqa: N802
            body = {'/version': version, '/code.tar': bundle}.get(self.path)
            self._reply(404) if body is None else self._reply(200, body)

        def do_POST(self) -> None:  # noqa: N802
            size = int(self.headers.get('Content-Length', 0))
            if self.path == '/video' and 0 < size <= MAX_VIDEO_BYTES:
                data = self.rfile.read(size)
                self._reply(200)
                print(f'\n===== 영상 저장: {save_video(data)} =====\n', flush=True)
                got_video.set()
                return
            name = self.path.removeprefix('/dataset/')
            if name in DATASET_FILES and 0 < size <= MAX_DATASET_BYTES:
                self._save_dataset(name, size)
                return
            if self.path != '/report' or not 0 < size <= MAX_REPORT_BYTES:
                self._reply(400)
                return
            text = self.rfile.read(size).decode(errors='replace')
            print(f'\n===== PC 2 결과 ({self.client_address[0]}) =====\n{text}\n', flush=True)
            self._reply(200)

    return Handler


def main() -> None:
    """묶고 나서 Ctrl+C 까지 내준다."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--repo', type=Path, default=Path.home() / 'a2_merge')
    parser.add_argument('--host', default='10.10.0.7', help='노트북 유선 주소')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--until-video', action='store_true', help='영상을 받으면 끝낸다')
    args = parser.parse_args()
    got_video = threading.Event()
    bundle = make_bundle(args.repo)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(bundle, got_video))
    print(f'코드 {len(bundle) / 1e6:.0f} MB 준비됨: http://{args.host}:{args.port}\n'
          '이제 VS Code 에서 2_run_remotely.py 를 열고 Run Remotely 를 누르세요.\n'
          '(a2_merge 코드를 고쳤으면 이 프로그램을 껐다 켜세요)', flush=True)
    try:
        if args.until_video:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            got_video.wait()
        else:
            server.serve_forever()
    except KeyboardInterrupt:
        print('\n끝')
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
