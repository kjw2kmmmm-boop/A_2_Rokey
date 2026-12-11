// 현장: 2D 지도(로봇 2대 위치·경로, 저장 칸 탱크 상태, 누출) + 로봇 상태 카드 + 탱크·밸브 + 카메라 썸네일.
// 기존 '모니터링'과 '카메라' 탭을 합친 화면이다.
import { el } from '../dom.js';
import { createSiteMap } from './sitemap.js';
import { createCameraTile } from './cameras.js';
import { TANK_STATE_LABELS } from '../adapters.js';

const STALE_CHECK_MS = 500;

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
      el('div', 'site-side', el('section', 'panel panel-side', el('div', 'panel-head', el('h2', null, '로봇')), robotList), tankPanel),
      camPanel));

  // ── 신호 끊김 표시 ──────────────────────────────────────
  const isOld = (t, now) => t === 0 || now - t > config.staleSec * 1000;
  function renderStale() {
    const now = Date.now();
    for (const r of config.robots) {
      const c = robotCards[r.id];
      const stale = isOld(c.lastPose, now) || isOld(c.lastState, now);
      c.badge.className = stale ? 'badge badge-stale' : 'badge badge-live';
      c.badge.textContent = c.lastPose === 0 && c.lastState === 0 ? '데이터 없음' : stale ? '신호 끊김' : '실시간';
      map.setStale(r.id, isOld(c.lastPose, now));
    }
    const tStale = isOld(lastTanks, now);
    tankBadge.className = tStale ? 'badge badge-stale' : 'badge badge-live';
    tankBadge.textContent = lastTanks === 0 ? '데이터 없음' : tStale ? '신호 끊김' : '실시간';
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
        el('span', `pill ${t.valve === 'OPEN' ? 'pill-warn' : 'pill-ok'}`, t.valve === 'OPEN' ? '밸브 열림' : '밸브 닫힘'));
    }));
  }

  return {
    setPose(id, p) {
      const c = robotCards[id];
      if (!c) return;
      c.lastPose = Date.now();
      c.pos.textContent = `x ${p.x.toFixed(2)} · y ${p.y.toFixed(2)} m · ${Math.round((p.yaw * 180) / Math.PI)}°`;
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
