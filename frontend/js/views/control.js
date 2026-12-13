// 작업 제어: 시작 · 정지(확인 창) · 비상정지(바로 실행) + 실행 결과 기록.
// 상단 바의 비상정지 버튼도 여기의 run() 을 써서 결과가 같은 기록에 남는다.
import { el } from '../common/dom.js';
import { formatClock } from '../common/format.js';

const LOG_MAX = 50;

export function createControlView(root, config, client, { onResult } = {}) {
  const S = config.services;
  const log = el('ul', 'log');
  const buttons = [];
  const extra = el('div', 'control-extra'); // 누출 대응 패널 자리 (leaktest.js)

  /** 서비스 호출 후 결과를 기록한다. 결과 { ok, text } 를 돌려준다 */
  async function run(label, srv, request = {}) {
    let result;
    try {
      const res = await client.callService(srv.name, srv.type, request, config.serviceTimeoutMs);
      result = { ok: !!res.success, text: `${label}: ${res.success ? '성공' : '실패'}${res.message ? ` — ${res.message}` : ''}` };
    } catch (e) {
      result = { ok: false, text: `${label}: ${e.message}` };
    }
    addLog(result.ok ? 'ok' : 'fail', result.text);
    onResult?.(result);
    return result;
  }

  function actionCard(title, desc, cls, srv, confirmText) {
    const b = el('button', `btn ${cls}`, title);
    b.type = 'button';
    b.addEventListener('click', async () => {
      if (confirmText && !window.confirm(confirmText)) return;
      b.disabled = true; // 응답 전 중복 클릭 방지
      await run(title, srv);
      b.disabled = !client.connected;
    });
    buttons.push(b);
    return el('div', 'action-card', el('div', null, el('h3', null, title), el('p', 'muted', desc)), b);
  }

  function addLog(kind, text) {
    const time = formatClock();
    log.prepend(el('li', kind, el('span', 'mono muted', time), text));
    while (log.children.length > LOG_MAX) log.lastChild.remove();
  }

  root.append(
    el('div', 'control-grid',
      actionCard('작업 시작', 'task_manager 에 작업 시작을 요청합니다. 확인 창이 뜹니다.', 'btn-primary', S.startTask, '작업을 시작할까요?'),
      actionCard('작업 정지', '진행 중인 작업을 정지합니다. 확인 창이 뜹니다.', 'btn-outline', S.stopTask, '작업을 정지할까요?'),
      actionCard('비상정지', '확인 없이 바로 실행됩니다. 상단 바에서도 누를 수 있습니다.', 'btn-danger', S.emergencyStop, null)),
    extra,
    el('section', 'panel',
      el('div', 'panel-head', el('h2', null, '실행 결과'), el('span', 'muted', `최근 ${LOG_MAX}건 · 안전 판단은 ROS 쪽(task_manager)이 한다`)),
      log),
  );

  return {
    extra,
    run,
    /** 연결이 끊기면 명령 버튼을 막는다 */
    setEnabled(enabled) {
      buttons.forEach((b) => (b.disabled = !enabled));
    },
    emergencyStop() {
      return run('비상정지', S.emergencyStop);
    },
  };
}
