// 누출 알림: 어느 화면에서든 팝업 + 경고음 + 해당 구역 CCTV 영상 + 대응 단계 표시.
// 프론트는 표시만 한다. 밸브 잠금·청소 등 대응은 ROS 쪽이 자동으로 진행한다.
import { el } from '../common/dom.js';
import { LEAK_STAGES } from '../adapters.js';
import { createCameraTile } from './cameras.js';

export function createLeakAlert(root, config, { mock, onLeakChange, cameraForZone }) {
  const title = el('h2');
  const stepper = el('ol', 'stepper');
  const result = el('p', 'leak-result');
  const camBox = el('div', 'leak-cam');
  const close = el('button', 'btn', '닫기');
  close.type = 'button';
  const panel = el('div', 'leak-panel', title, stepper, result, camBox, close);
  root.append(panel);
  root.classList.add('hidden');

  let current = null; // { eventId, zone, camId }

  // 브라우저는 사용자가 한 번 클릭하기 전에는 소리를 막는다. 첫 클릭 때 오디오를 미리 열어 둔다.
  let audio = null;
  const unlock = () => {
    try {
      audio ||= new (window.AudioContext || window.webkitAudioContext)();
      audio.resume();
    } catch (e) {
      console.warn('오디오 초기화 실패', e);
    }
  };
  window.addEventListener('pointerdown', unlock, { once: true });

  close.addEventListener('click', () => {
    root.classList.add('hidden');
    camBox.replaceChildren(); // 영상 스트림 끊기
  });

  function beep() {
    if (!audio || audio.state !== 'running') {
      console.warn('경고음 생략: 화면을 한 번 클릭해야 소리가 납니다');
      return;
    }
    try {
      const o = audio.createOscillator();
      o.frequency.value = 880;
      o.connect(audio.destination);
      o.start();
      o.stop(audio.currentTime + 0.4);
    } catch (e) {
      console.warn('경고음 재생 실패 (브라우저가 소리를 막았을 수 있음)', e);
    }
  }

  function showCamera(camId) {
    const cam = config.cameras.find((c) => c.id === camId);
    camBox.replaceChildren(cam ? createCameraTile(config, cam, { mock }) : el('p', 'muted', '이 구역을 비추는 CCTV가 없습니다'));
  }

  return {
    update(leak) {
      const isNew = !current || current.eventId !== leak.eventId;
      if (isNew) {
        current = { eventId: leak.eventId, zone: leak.zone, camId: cameraForZone(leak.zone) };
        beep();
        showCamera(current.camId);
      }
      // 재확인 단계부터는 로봇 손목 카메라로 전환
      if (leak.stage === 'rechecking' && current.camId !== 'arm') {
        current.camId = 'arm';
        showCamera('arm');
      }
      root.classList.remove('hidden');
      title.textContent = `⚠ 누출 감지 — ${leak.zone} 구역 (${leak.source})`;

      const idx = LEAK_STAGES.findIndex((s) => s.id === leak.stage);
      stepper.replaceChildren(
        ...LEAK_STAGES.map((s, i) => el('li', i < idx ? 'done' : i === idx ? 'now' : null, s.label)),
      );
      if (leak.stage === 'done') result.textContent = '대응 완료 — 이력에 기록됩니다.';
      else if (leak.stage === 'rework') result.textContent = '재작업 필요 — 로봇이 청소를 다시 진행합니다.';
      else result.textContent = '로봇이 대응 중입니다.';
      result.className = `leak-result ${leak.stage === 'done' ? 'ok' : leak.stage === 'rework' ? 'fail' : ''}`;

      onLeakChange(leak.stage === 'done' ? null : leak);
    },
  };
}
