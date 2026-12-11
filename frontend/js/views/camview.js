// 카메라: CCTV 4대 + 로봇 카메라 2대.
// 고른 카메라를 크게 보여 주고, 그 밑에 작은 2D 지도와 카메라 정보를 둔다. 오른쪽은 6대 목록(썸네일).
// 고르는 방법: 썸네일 클릭 · 숫자키 1~6 · 지도의 CCTV 아이콘이나 로봇 클릭.
import { el } from '../dom.js';
import { createSiteMap } from './sitemap.js';
import { createCameraTile } from './cameras.js';
import { TANK_STATE_LABELS } from '../adapters.js';

const STALE_CHECK_MS = 500;
const KIND_LABELS = { cctv: 'CCTV', robot: '로봇 카메라' };

export function createCameraView(root, config, { mock, isActive }) {
  const cams = config.cameras;
  const robotById = Object.fromEntries(config.robots.map((r) => [r.id, r]));
  const map = createSiteMap(config, { onCamera: (id) => select(id) });
  const robotSeen = Object.fromEntries(config.robots.map((r) => [r.id, { pose: 0, state: 0, data: null }]));
  let tanks = [];
  let selected = null;

  // ── 큰 화면 ─────────────────────────────────────────────
  const mainTitle = el('h2');
  const mainSub = el('span', 'muted');
  const mainBox = el('div', 'camview-main-box');
  const mainPanel = el('section', 'panel camview-main',
    el('div', 'panel-head', mainTitle, mainSub, el('span', 'muted small panel-tools', '숫자키 1~6 으로 바꾸기')),
    mainBox);

  // ── 작은 2D 지도 ────────────────────────────────────────
  const mapPanel = el('section', 'panel camview-map',
    el('div', 'panel-head', el('h2', null, '위치'), el('span', 'muted small', 'CCTV 아이콘이나 로봇을 누르면 그 카메라로 바뀝니다')),
    el('div', 'map-box', map.svg));

  // ── 고른 카메라 정보 ────────────────────────────────────
  const infoBody = el('div', 'camview-info-body');
  const infoBadge = el('span');
  const infoPanel = el('section', 'panel camview-info',
    el('div', 'panel-head', el('h2', null, '카메라 정보'), infoBadge),
    infoBody);

  // ── 썸네일 목록 (CCTV / 로봇으로 나눠서) ──────────────────
  const thumbs = {};
  const group = (kind) => {
    const list = el('div', 'thumb-list');
    cams.forEach((cam, i) => {
      if (cam.kind !== kind) return;
      const tile = createCameraTile(config, cam, { mock, query: config.thumbQuery });
      const key = el('span', 'thumb-key', String(i + 1));
      tile.append(key);
      tile.title = `${cam.name} (${i + 1})`;
      tile.addEventListener('click', () => select(cam.id));
      thumbs[cam.id] = tile;
      list.append(tile);
    });
    return el('div', 'thumb-group', el('h3', null, KIND_LABELS[kind]), list);
  };
  const listPanel = el('section', 'panel camview-list',
    el('div', 'panel-head', el('h2', null, `카메라 ${cams.length}대`)),
    el('div', 'thumb-scroll', group('cctv'), group('robot')));

  root.append(el('div', 'camview', mainPanel, el('div', 'camview-bottom', mapPanel, infoPanel), listPanel));

  // 숫자키 1~6: 이 화면이 보일 때만, 입력칸에 글자를 칠 때는 무시
  window.addEventListener('keydown', (e) => {
    if (!isActive() || e.ctrlKey || e.altKey || e.metaKey) return;
    if (['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement?.tagName)) return;
    const n = Number(e.key);
    if (Number.isInteger(n) && n >= 1 && n <= cams.length) select(cams[n - 1].id);
  });

  function select(camId) {
    const cam = cams.find((c) => c.id === camId);
    if (!cam || camId === selected) return;
    selected = camId;
    // 큰 화면 타일은 고를 때마다 새로 만든다 (이전 스트림은 화면에서 빠지면서 끊긴다)
    mainBox.replaceChildren(createCameraTile(config, cam, { mock }));
    mainTitle.textContent = cam.name;
    mainSub.textContent = cam.topic;
    for (const [id, t] of Object.entries(thumbs)) t.classList.toggle('active', id === camId);
    map.selectCamera(camId);
    renderInfo();
  }

  // ── 정보 칸 ─────────────────────────────────────────────
  const isOld = (t, now) => t === 0 || now - t > config.staleSec * 1000;
  const row = (k, v) => [el('dt', null, k), el('dd', null, v)];

  function renderInfo() {
    const cam = cams.find((c) => c.id === selected);
    if (!cam) return;
    if (cam.kind === 'robot') {
      const robot = robotById[cam.robot];
      const seen = robotSeen[cam.robot];
      const d = seen?.data;
      infoBody.replaceChildren(el('dl', 'kv-grid',
        ...row('종류', `${KIND_LABELS.robot} · ${robot?.name ?? cam.robot}`),
        ...row('상태', d?.state ?? '-'),
        ...row('작업', d?.task ?? '-'),
        ...row('배터리', Number.isFinite(d?.battery) ? `${d.battery}%` : '-'),
        ...row('운반', tanks.filter((t) => t.zone === cam.robot).map((t) => `탱크 ${t.id}`).join(', ') || '없음')));
    } else {
      const inView = tanks.filter((t) => cam.zones.includes(t.zone));
      infoBody.replaceChildren(
        el('dl', 'kv-grid', ...row('종류', KIND_LABELS.cctv), ...row('구역', cam.zones.join(' · ') || '-')),
        el('div', 'camview-tanks',
          ...(inView.length
            ? inView.map((t) => el('div', 'camview-tank',
              el('strong', null, t.zone), el('span', null, `탱크 ${t.id}`),
              el('span', 'muted', TANK_STATE_LABELS[t.state] ?? t.state),
              el('span', `pill ${t.valve === 'OPEN' ? 'pill-warn' : 'pill-ok'}`, t.valve === 'OPEN' ? '밸브 열림' : '밸브 닫힘')))
            : [el('p', 'empty', '이 구역에 탱크 없음')])));
    }
    renderBadge();
  }

  // 로봇 카메라는 그 로봇의 상태 신호, CCTV 는 표시하지 않음 (영상 신호는 영상 칸에서 '신호 없음'으로 보인다)
  function renderBadge() {
    const now = Date.now();
    for (const r of config.robots) map.setStale(r.id, isOld(robotSeen[r.id].pose, now));
    const cam = cams.find((c) => c.id === selected);
    const seen = cam?.kind === 'robot' ? robotSeen[cam.robot] : null;
    if (!seen) {
      infoBadge.className = 'hidden';
      return;
    }
    const stale = isOld(seen.pose, now) || isOld(seen.state, now);
    infoBadge.className = stale ? 'badge badge-stale' : 'badge badge-live';
    infoBadge.textContent = seen.pose === 0 && seen.state === 0 ? '데이터 없음' : stale ? '신호 끊김' : '실시간';
  }
  setInterval(renderBadge, STALE_CHECK_MS);

  select(cams[0]?.id);

  return {
    select,
    setPose(id, p) {
      if (!robotSeen[id]) return;
      robotSeen[id].pose = Date.now();
      map.setPose(id, p);
    },
    setRobotState(id, s) {
      if (!robotSeen[id]) return;
      robotSeen[id].state = Date.now();
      robotSeen[id].data = s;
      if (cams.find((c) => c.id === selected)?.robot === id) renderInfo();
    },
    setTanks(t) {
      tanks = t;
      map.setTanks(t);
      renderInfo();
    },
    setLeak(l) {
      map.setLeak(l);
    },
  };
}
