"""프론트엔드 개발용 웹 서버. 브라우저가 예전 JS/CSS 를 붙잡고 있지 않도록 캐시를 끈다.

python3 -m http.server 는 캐시 금지 헤더를 보내지 않아서, 파일을 고친 뒤 F5 를 눌러도
예전 화면이 나올 수 있다. 이 서버는 매번 새 파일을 받게 한다. 표준 라이브러리만 쓴다.

사용 (저장소 루트에서):
    python3 frontend/tools/serve.py          # http://localhost:8000
    python3 frontend/tools/serve.py 8001     # 포트 바꾸기
"""
import functools
import http.server
import pathlib
import sys

DEFAULT_PORT = 8000
FRONTEND_DIR = pathlib.Path(__file__).resolve().parent.parent


class NoCacheHandler(http.server.SimpleHTTPRequestHandler):
    """모든 응답에 캐시 금지 헤더를 붙인다."""

    def end_headers(self) -> None:
        """응답 헤더를 끝내기 전에 캐시 금지 헤더를 넣는다."""
        self.send_header('Cache-Control', 'no-store, must-revalidate')
        self.send_header('Expires', '0')
        super().end_headers()


def main() -> None:
    """지정 포트(기본 8000)에서 frontend 폴더를 서비스한다."""
    port = int(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_PORT
    handler = functools.partial(NoCacheHandler, directory=str(FRONTEND_DIR))
    with http.server.ThreadingHTTPServer(('0.0.0.0', port), handler) as server:
        print(f'프론트엔드: http://localhost:{port}   미리보기: http://localhost:{port}/?mock=1   (종료: Ctrl+C)')
        server.serve_forever()


if __name__ == '__main__':
    main()
