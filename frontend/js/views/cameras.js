// 카메라 영상 타일 (현장·카메라·누출 알림에서 공용). 영상은 web_video_server(MJPEG)로 받는다.
import { el } from '../common/dom.js';
import { createMockFeed } from '../mockcam.js';

/** query 를 주면 화질 옵션을 바꾼다 (썸네일은 config.thumbQuery) */
export function streamUrl(config, cam, query = config.videoQuery) {
  // web_video_server 는 %2F 를 / 로 되돌리지 않아 토픽을 못 찾는다
  const topic = encodeURIComponent(cam.topic).replaceAll('%2F', '/');
  return `${config.videoServerUrl}/stream?topic=${topic}&${query}`;
}

/** 영상 타일 하나. 신호가 없으면 '신호 없음'을 보여주고 5초마다 다시 시도한다. */
export function createCameraTile(config, cam, { mock = false, query = config.videoQuery } = {}) {
  if (mock) {
    // 미리보기 모드에는 영상 서버가 없으므로 가짜 영상을 그린다
    const canvas = createMockFeed(cam);
    canvas.className = 'cam-canvas';
    return el('div', 'cam', canvas, el('div', 'cam-label', cam.name));
  }
  // MJPEG 스트림은 load 이벤트가 오지 않을 수 있으므로, 'error 가 나면 신호 없음' 방식으로만 처리한다.
  const img = el('img', 'hidden'); // src 가 없을 때 깨진 이미지 아이콘이 보이지 않게 숨김
  img.alt = cam.name;
  const overlay = el('div', 'cam-overlay', '신호 없음');
  const tile = el('div', 'cam', img, overlay, el('div', 'cam-label', cam.name));
  const load = () => {
    img.src = `${streamUrl(config, cam, query)}&t=${Date.now()}`;
    img.classList.remove('hidden');
    overlay.classList.add('hidden');
  };
  img.addEventListener('error', () => {
    img.classList.add('hidden');
    overlay.classList.remove('hidden');
    setTimeout(load, 5000);
  });
  load();
  return tile;
}
