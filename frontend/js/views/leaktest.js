// 누출 대응 패널 (작업 제어 탭): 작업 관리자(task_manager) 상태 + 복구 요청 + 누출 시험(탱크 앞에 누출 만들기).
// 화면은 요청과 표시만 한다. 지금 그 요청을 받아도 되는지는 ROS 쪽이 판단하고, 거절하면 이유가 실행 결과에 남는다.
import { el } from '../common/dom.js';
import { STALE_CHECK_MS, isStale, renderLiveBadge } from '../common/freshness.js';

const CM_PER_M = 100;

/**
 * @param {HTMLElement} root 패널을 넣을 자리
 * @param {object} config CONFIG
 * @param {{run: function(string, object, object=): Promise<{ok: boolean, text: string}>}} deps
 *   run(이름, 서비스, 요청) = 서비스 호출 + 실행 결과 기록 (control.js)
 */
export function createLeakTestView(root, config, { run, publish }) {
  const S = config.services;
  let enabled = false; // ROS 연결됨
  let busy = false; // 응답 대기 중 (중복 클릭 방지)
  let scenario = null; // 마지막으로 받은 누출 시험 상태
  let scenarioMs = 0;
  let safetyMs = 0;

  // ── 작업 관리자 상태 + 복구 ──
  const safetyBadge = el('span', 'badge badge-stale', '데이터 없음');
  const mode = el('strong', 'safety-mode', '-');
  const detail = el('dl', 'kv-grid');
  const recovery = [
    button('복구 승인', 'btn-primary', S.approveRecovery, '현장이 깨끗한지 확인했나요? 복구를 승인하면 작업이 다시 시작됩니다.'),
    button('비상정지 해제', 'btn-outline', S.releaseEstop, '현장이 안전한지 확인했나요? 비상정지를 해제합니다.'),
    button('작업 재개', 'btn-outline', S.resume, '멈춘 작업을 다시 시작할까요?'),
    button('사건 종료', 'btn-outline', S.closeIncident, '누출 사건을 종료할까요? 사람이 직접 처리한 경우에 씁니다.'),
    button('초기화', 'btn-outline', S.reset, '작업을 처음 상태로 되돌릴까요?'),
  ];

  // ── 누출 시험 ──
  const simBadge = el('span', 'badge badge-stale', '데이터 없음');
  const tankSelect = el('select');
  const severitySelect = el('select', null,
    el('option', { value: 'Weak' }, '소 (약함)'),
    el('option', { value: 'Medium' }, '중 (보통)'),
    el('option', { value: 'Strong' }, '강 (빠름)'),
  );
  severitySelect.value = 'Strong';
  const diameter = el('input');
  diameter.type = 'range';
  const diameterText = el('span', 'mono');
  const now = el('p', 'muted');
  const inject = el('button', 'btn btn-danger', '서서히 발생');
  inject.type = 'button';
  // 2026-12-17: 새 IBC 기준 누출 하나만 만든다 (탱크 앞 1.2 m, 앞뒤 1 m × 좌우 0.46 m, 한 번에 깔림)
  const injectNow = el('button', 'btn btn-danger', '누출 발생');
  injectNow.type = 'button';
  const clear = el('button', 'btn btn-outline', '치우기');
  clear.type = 'button';
  // 팔이 차체 밑까지 내려가지 않게 누출을 앞뒤 반씩 닦는다. 1번만: 로봇 쪽 반만 닦고 끝 (시험용)
  const passesSelect = el('select', null,
    el('option', { value: '2' }, '1번 + 2번 (반씩 두 번, 전체)'),
    el('option', { value: '1' }, '1번만 (로봇 쪽 반)'),
  );

  function button(label, cls, srv, confirmText) {
    const b = el('button', `btn ${cls}`, label);
    b.type = 'button';
    b.addEventListener('click', () => {
      if (window.confirm(confirmText)) request(label, srv);
    });
    return b;
  }

  async function request(label, srv, body) {
    busy = true;
    refresh();
    await run(label, srv, body);
    busy = false;
    refresh();
  }

  const tankName = (id) => scenario?.tanks.find((t) => t.id === id)?.name ?? id;
  const showDiameter = () => (diameterText.textContent = `${Math.round(diameter.value)} cm`);

  diameter.addEventListener('input', showDiameter);
  /** severity: 번지는 속도. 'Instant' 면 고른 지름으로 바로 깔린다 */
  const injectWith = (severity, diameterCm = Number(diameter.value)) => {
    publish?.(config.topics.cleanPasses, { data: Number(passesSelect.value) });
    request(`누출 발생 (${tankName(tankSelect.value)})`, S.injectLeak, {
      tank_id: tankSelect.value,
      diameter_m: diameterCm / CM_PER_M,
      severity,
    });
  };
  inject.addEventListener('click', () => injectWith(severitySelect.value));
  injectNow.addEventListener('click', () => injectWith('Instant', Number(diameter.max)));
  clear.addEventListener('click', () => request('누출 치우기', S.clearLeak));

  /** 신호 끊김 배지와 버튼 잠금을 다시 계산한다 */
  function refresh() {
    const nowMs = Date.now();
    const simStale = isStale(scenarioMs, nowMs, config.staleSec);
    renderLiveBadge(safetyBadge, { hasData: safetyMs > 0, stale: isStale(safetyMs, nowMs, config.staleSec) });
    renderLiveBadge(simBadge, { hasData: scenarioMs > 0, stale: simStale });
    const simReady = enabled && !busy && !simStale && !!scenario?.connected;
    inject.disabled = !simReady || !!scenario.active;
    injectNow.disabled = inject.disabled;
    clear.disabled = !simReady || !scenario.active;
    recovery.forEach((b) => (b.disabled = !enabled || busy));
    if (simStale || !scenario) now.textContent = '누출 시험 노드(leak_scenario)의 신호가 없습니다.';
    else if (!scenario.connected) now.textContent = '시뮬레이터와 연결되지 않았습니다. Isaac Sim의 leak_scenario.py 를 켜세요.';
    else if (!scenario.active) now.textContent = '지금은 누출이 없습니다.';
    else {
      const a = scenario.active;
      const detail = a.waitingForValve ? '밸브 개방 대기'
        : a.stopReason === 'valve_open_timeout' ? '밸브 개방 시간 초과'
        : a.stopReason === 'valve_unavailable' ? '밸브 상태를 읽을 수 없음'
        : a.stopReason === 'valve_closed' ? '밸브 폐쇄로 분출 중단'
        : a.targetReached && a.leaking ? '오염 범위 상한 도달 · 분출 중'
        : a.leaking ? '분출 및 확산 중' : '';
      const size = a.diameterM === null ? '' : ` · 젖은 길이 ${Math.round(a.diameterM * CM_PER_M)} cm`;
      now.textContent = `${tankName(a.tankId)} 앞 누출${size}${detail ? ` · ${detail}` : ''}`;
    }
  }

  const field = (label, ...children) => el('label', 'field', label, ...children);
  root.append(
    el('section', 'panel',
      el('div', 'panel-head', el('h2', null, '작업 관리자 상태'), safetyBadge),
      mode, detail, el('div', 'button-row', ...recovery)),
    el('section', 'panel',
      el('div', 'panel-head', el('h2', null, '누출 시험'), simBadge),
      el('div', 'filters',
        field('어느 탱크 앞에', tankSelect),
        field('누출 크기', el('span', 'mono', '앞뒤 1 m × 좌우 46 cm (탱크 앞 1.2 m, 한 번에)')),
        field('청소', passesSelect)),
      now, el('div', 'button-row', injectNow, clear)),
  );
  setInterval(refresh, STALE_CHECK_MS);
  refresh();

  return {
    setEnabled(value) {
      enabled = value;
      refresh();
    },
    /** adapters.toSafetyStatus 결과 */
    setSafety(s) {
      safetyMs = Date.now();
      mode.textContent = s.modeLabel;
      mode.className = `safety-mode mode-${s.mode}`;
      const rows = [['작업', s.runState], ['대응 단계', s.phaseLabel], ['이유', s.reason || '-']];
      if (s.blocker) rows.push(['승인 막힘', s.blocker]);
      detail.replaceChildren(...rows.flatMap(([k, v]) => [el('dt', null, k), el('dd', null, v)]));
      refresh();
    },
    /** adapters.toLeakScenario 결과 */
    setScenario(s) {
      const first = !scenario;
      const ids = (x) => (x?.tanks ?? []).map((t) => `${t.id}:${t.name}`).join();
      if (ids(s) !== ids(scenario)) { // 목록이 바뀔 때만 다시 그린다 (고른 값이 풀리지 않게)
        const keep = tankSelect.value;
        tankSelect.replaceChildren(...s.tanks.map((t) => {
          const o = el('option', null, `${t.name} (${t.id})`);
          o.value = t.id;
          return o;
        }));
        if (s.tanks.some((t) => t.id === keep)) tankSelect.value = keep;
      }
      if (first) {
        diameter.min = Math.round(s.diameter.min * CM_PER_M);
        diameter.max = Math.round(s.diameter.max * CM_PER_M);
        diameter.value = Math.round(s.diameter.default * CM_PER_M);
        showDiameter();
      }
      scenario = s;
      scenarioMs = Date.now();
      refresh();
    },
  };
}
