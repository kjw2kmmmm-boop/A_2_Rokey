// 카메라 영상 타일 (현장·카메라·누출 알림에서 공용). 영상은 web_video_server(MJPEG)로 받는다.
import { el } from '../common/dom.js';
import { createMockFeed } from '../mockcam.js';

const RETRY_MS = 5000;
const FIRST_FRAME_MS = 5000; // 이 안에 첫 장이 안 오면 '신호 없음'. 영상이 없어도 브라우저는 오류를 알려주지 않는다
const FRAME_CHECK_MS = 200;
const MAX_STREAMS = 6; // 브라우저가 한 서버(주소:포트)에 동시에 여는 연결 수 (HTTP/1.1)

// 지금 화면에 보이는 타일. 영상을 받을 자리를 나눠 준다
const visibleTiles = new Set();

/** 보이는 타일이 MAX_STREAMS 보다 많으면 큰 화면 → 썸네일 순으로 주고, 이미 크게 나오는 카메라의 썸네일부터 쉰다. */
function shareStreams() {
  const big = new Set([...visibleTiles].filter((t) => t.big).map((t) => t.camId));
  const rank = (t) => (t.big ? 0 : big.has(t.camId) ? 2 : 1);
  const order = [...visibleTiles].sort((a, b) => rank(a) - rank(b));
  order.slice(MAX_STREAMS).forEach((t) => t.pause(big.has(t.camId) ? '크게 보는 중' : '대기 중'));
  order.slice(0, MAX_STREAMS).forEach((t) => t.play());
}

/** query 를 주면 화질 옵션을 바꾼다 (썸네일은 config.thumbQuery) */
export function streamUrl(config, cam, query = config.videoQuery) {
  // web_video_server 는 %2F 를 / 로 되돌리지 않아 토픽을 못 찾는다
  const topic = encodeURIComponent(cam.topic).replaceAll('%2F', '/');
  return `${config.videoServerUrl}/stream?topic=${topic}&${query}`;
}

/**
 * 영상 타일 하나. 첫 장이 올 때까지 '연결 중', 신호가 없으면 '신호 없음'을 보여주고 5초마다 다시 시도한다.
 * 화면에 보일 때만 영상을 받는다. 안 보이는 탭의 타일까지 받으면 연결 수 한도에 걸려 나머지 영상이 안 뜬다.
 */
export function createCameraTile(config, cam, { mock = false, query = config.videoQuery } = {}) {
  if (mock) {
    // 미리보기 모드에는 영상 서버가 없으므로 가짜 영상을 그린다
    const canvas = createMockFeed(cam);
    canvas.className = 'cam-canvas';
    return el('div', 'cam', canvas, el('div', 'cam-label', cam.name));
  }
  // MJPEG 은 load 이벤트가 오지 않을 수 있으므로, 그림 크기가 생겼는지로 첫 장이 왔는지 본다.
  const img = el('img', 'hidden'); // src 가 없을 때 깨진 이미지 아이콘이 보이지 않게 숨김
  img.alt = cam.name;
  const overlay = el('div', 'cam-overlay', '연결 중');
  const tile = el('div', 'cam', img, overlay, el('div', 'cam-label', cam.name));
  let playing = false;
  let retry = null;
  let frameCheck = null;
  const showText = (text) => {
    overlay.textContent = text;
    overlay.classList.remove('hidden');
  };
  const disconnect = () => {
    clearTimeout(retry);
    clearInterval(frameCheck);
    img.removeAttribute('src'); // 연결을 바로 끊는다
    img.classList.add('hidden');
  };
  const fail = () => {
    if (!playing) return;
    disconnect();
    showText('신호 없음');
    retry = setTimeout(connect, RETRY_MS);
  };
  const connect = () => {
    const startedAt = Date.now();
    img.src = `${streamUrl(config, cam, query)}&t=${startedAt}`;
    frameCheck = setInterval(() => {
      if (img.naturalWidth > 0) {
        clearInterval(frameCheck);
        img.classList.remove('hidden');
        overlay.classList.add('hidden');
      } else if (Date.now() - startedAt > FIRST_FRAME_MS) {
        fail();
      }
    }, FRAME_CHECK_MS);
  };
  img.addEventListener('error', fail);
  const stream = {
    camId: cam.id,
    big: query === config.videoQuery,
    play() {
      if (playing) return;
      playing = true;
      showText('연결 중');
      connect();
    },
    pause(text) {
      playing = false;
      disconnect();
      showText(text);
    },
  };
  new IntersectionObserver((entries) => {
    const now = entries[entries.length - 1].isIntersecting;
    if (now === visibleTiles.has(stream)) return;
    if (now) {
      visibleTiles.add(stream);
    } else {
      visibleTiles.delete(stream);
      stream.pause('연결 중');
    }
    shareStreams();
  }).observe(tile);
  return tile;
}
