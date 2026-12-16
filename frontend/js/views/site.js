// 현장: 2D 지도(로봇 2대 위치·경로, 저장 칸 탱크 상태, 누출) + 로봇 상태 카드 + 탱크·밸브 + 카메라 썸네일.
// 기존 '모니터링'과 '카메라' 탭을 합친 화면이다.
import { el } from '../common/dom.js';
import { createSiteMap } from './sitemap.js';
import { createCameraTile } from './cameras.js';
import { TANK_STATE_LABELS } from '../adapters.js';
import { STALE_CHECK_MS, isStale, renderLiveBadge } from '../common/freshness.js';
import { radToDeg } from '../common/geometry.js';

/** onOpenCamera(camId): 카메라 썸네일·지도 CCTV 아이콘을 누르면 불린다 (카메라 탭에서 크게 보기) */
export function createSiteView(root, config, { mock, onOpenCamera }) {
  const map = createSiteMap(config, { onCamera: onOpenCamera });
  const robotNames = Object.fromEntries(config.robots.map((r) => [r.id, r.name]));

  // ── 지도 카드 ───────────────────────────────────────────
  const legend = el('div', 'legend',
    ...config.robots.map((r) => {
      const dot = el('span', 'dot');
      dot.style.background = r.color;
      return el('span', 'legend-item', dot, r.name);
    }),
    el('span', 'legend-item', el('span', 'dot dot-tank'), '탱크'),
    el('span', 'legend-item', el('span', 'dot dot-valve'), '밸브'),
    el('span', 'legend-item', el('span', 'dot dot-estop'), '비상정지 버튼'));

  const toggle = (label, onChange) => {
    const input = el('input');
    input.type = 'checkbox';
    input.checked = true;
    input.addEventListener('change', () => onChange(input.checked));
    return el('label', 'chip-toggle', input, label);
  };
  const clearTrail = el('button', 'btn btn-ghost btn-sm', '경로 지우기');
  clearTrail.type = 'button';
  clearTrail.addEventListener('click', () => map.clearTrails());

  const mapCard = el('section', 'panel panel-map',
    el('div', 'panel-head',
      el('h2', null, '현장 지도'), el('span', 'muted', '12 × 7 m · Isaac Sim 씬 기준'),
      el('div', 'panel-tools', toggle('바닥선', (v) => map.showLines(v)), toggle('안전설비', (v) => map.showSafety(v)), clearTrail)),
    el('div', 'map-box', map.svg),
    legend);

  // ── 로봇 카드 ───────────────────────────────────────────
  const robotCards = {};
  const robotList = el('div', 'robot-list');
  for (const r of config.robots) {
    const badge = el('span');
    const state = el('strong', null, '-');
    const task = el('span', null, '-');
    const pos = el('span', 'mono', '-');
    const batteryBar = el('span', 'bar-fill');
    const batteryText = el('span', 'mono');
    const icon = el('span', 'robot-icon');
    icon.style.background = r.color;
    const card = el('article', 'robot-card',
      el('div', 'robot-card-head', icon, el('div', null, el('div', 'robot-name', r.name), el('div', 'muted small', r.role)), badge),
      el('dl', 'kv-grid',
        el('dt', null, '상태'), el('dd', null, state),
        el('dt', null, '작업'), el('dd', null, task),
        el('dt', null, '위치'), el('dd', null, pos),
        el('dt', null, '배터리'), el('dd', 'battery', el('span', 'bar', batteryBar), batteryText)));
    robotList.append(card);
    robotCards[r.id] = { badge, state, task, pos, batteryBar, batteryText, lastPose: 0, lastState: 0, data: null };
  }

  // ── 탱크 · 밸브 ─────────────────────────────────────────
  const tankBody = el('div', 'tank-list');
  const tankBadge = el('span');
  const tankPanel = el('section', 'panel panel-side',
    el('div', 'panel-head', el('h2', null, '탱크 · 밸브'), tankBadge),
    tankBody);
  let lastTanks = 0;

  // ── 5-3 실측 패널: 8기 IBC + A·B 작업장 (/facility/* 실측 경로) ────────────
  // A·B는 저장 칸이 아니라 작업장이다. 미확인(관측 없음·지연·NaN)은 정상값
  // 자리에 표시하지 않고 '미확인'과 사유를 보여준다.
  const facilityBody = el('div', 'tank-list');
  const facilityPanel = el('section', 'panel panel-side',
    el('div', 'panel-head',
      el('h2', null, 'IBC 실측 · 8기'),
      el('span', 'muted', '위치 · 실측량 · 연결 · 흐름')),
    facilityBody);

  function setFacility(snapshot) {
    facilityBody.replaceChildren(
      ...snapshot.tanks.map((row) => el('div', 'tank-row',
        el('span', 'tank-id', row.id),
        el('span', 'muted small', `위치 ${row.location}`),
        el('span', 'tank-state', row.phaseLabel),
        el('span', 'mono', row.volumeText),
        row.unknown ? el('span', 'pill pill-warn', `미확인 · ${row.reason}`) : el('span'))),
      ...snapshot.stations.map((row) => el('div', 'tank-row',
        el('span', 'tank-id', `작업장 ${row.id}`),
        el('span', 'muted small', `배관 ${row.pipeLabel} · ${row.tankId}`),
        el('span', 'tank-state', `공급 ${row.flowLabel}`),
        el('span', 'mono', row.volumeText),
        row.unknown ? el('span', 'pill pill-warn', `미확인 · ${row.reason}`) : el('span'))));
  }

  // ── 카메라 ──────────────────────────────────────────────
  const camStrip = el('div', 'cam-strip');
  for (const cam of config.cameras) {
    const tile = createCameraTile(config, cam, { mock, query: config.thumbQuery });
    tile.title = '클릭하면 카메라 탭에서 크게 보기';
    tile.addEventListener('click', () => onOpenCamera(cam.id));
    camStrip.append(tile);
  }
  const camPanel = el('section', 'panel panel-cams',
    el('div', 'panel-head', el('h2', null, '카메라'), el('span', 'muted', '클릭하면 카메라 탭에서 크게 보기')),
    camStrip);

  root.append(
    el('div', 'site',
      mapCard,
      el('div', 'site-side', el('section', 'panel panel-side', el('div', 'panel-head', el('h2', null, '로봇')), robotList), tankPanel, facilityPanel),
      camPanel));

  // ── 신호 끊김 표시 ──────────────────────────────────────
  const isOld = (t, now) => isStale(t, now, config.staleSec);
  function renderStale() {
    const now = Date.now();
    for (const r of config.robots) {
      const c = robotCards[r.id];
      renderLiveBadge(c.badge, {
        hasData: c.lastPose !== 0 || c.lastState !== 0,
        stale: isOld(c.lastPose, now) || isOld(c.lastState, now),
      });
      map.setStale(r.id, isOld(c.lastPose, now));
    }
    renderLiveBadge(tankBadge, { hasData: lastTanks !== 0, stale: isOld(lastTanks, now) });
  }
  setInterval(renderStale, STALE_CHECK_MS);
  renderStale();
  setTanksList([]);

  function setTanksList(tanks) {
    if (!tanks.length) {
      tankBody.replaceChildren(el('p', 'empty', '탱크 정보 없음'));
      return;
    }
    tankBody.replaceChildren(...tanks.map((t) => {
      const fill = el('span', 'bar-fill');
      fill.style.width = `${t.fill ?? 0}%`;
      return el('div', 'tank-row',
        el('span', 'tank-id', t.id), el('span', 'muted small', robotNames[t.zone] ?? t.zone),
        el('span', 'tank-state', TANK_STATE_LABELS[t.state] ?? t.state),
        el('span', 'bar', fill),
        el('span', 'pill pill-warn', '밸브 미확인'));
    }));
  }

  return {
    /** 5-3 실측 스냅숏(8기 IBC + A·B 작업장)을 실측 패널에 반영한다. */
    setFacility(snapshot) {
      setFacility(snapshot);
    },
    setPose(id, p) {      const c = robotCards[id];
      if (!c) return;
      c.lastPose = Date.now();
      c.pos.textContent = `x ${p.x.toFixed(2)} · y ${p.y.toFixed(2)} m · ${Math.round(radToDeg(p.yaw))}°`;
      map.setPose(id, p);
    },
    setRobotState(id, s) {
      const c = robotCards[id];
      if (!c) return;
      c.lastState = Date.now();
      c.state.textContent = s.state;
      c.task.textContent = s.task;
      const b = Number.isFinite(s.battery) ? Math.max(0, Math.min(100, s.battery)) : null;
      c.batteryBar.style.width = `${b ?? 0}%`;
      c.batteryBar.classList.toggle('bar-low', b !== null && b < 20);
      c.batteryText.textContent = b === null ? '-' : `${b}%`;
    },
    setTanks(tanks) {
      lastTanks = Date.now();
      map.setTanks(tanks);
      setTanksList(tanks);
    },
    setLeak(l) {
      map.setLeak(l);
    },
    /** 구역(저장 칸)을 비추는 CCTV id. 없으면 null */
    cameraForZone(zone) {
      return config.cameras.find((c) => c.zones.includes(zone))?.id ?? null;
    },
  };
}
