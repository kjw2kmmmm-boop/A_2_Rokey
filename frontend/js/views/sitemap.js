// 현장 2D 지도 (로봇청소기 앱 방식): 창고 도면 + 저장 칸(탱크 상태) + 밸브 + 로봇 2대 위치·방향·이동 경로 + 누출 위치.
// 도면 좌표는 map 프레임(m, x 오른쪽 · y 위쪽). SVG 는 y 가 아래쪽이므로 뒤집어서 그린다.
import { FACILITY_LAYOUT as L } from '../facility_layout.js';

const NS = 'http://www.w3.org/2000/svg';
const PX_PER_M = 100; // 1 m = 100 SVG 단위 (선 두께 등을 m 단위 감각으로 맞추기 위함)
const MARGIN = 40;
const WALL_M = 0.15; // 외벽 두께 (씬 README)
const ROBOT_RADIUS_M = 0.38;
const CCTV_CONE_M = 2.6; // 지도에 그리는 CCTV 시야 길이 (그림용)
const CCTV_HALF_ANGLE_RAD = 0.6;
const ROBOT_CONE_M = 1.6; // 로봇 카메라 시야 길이 (그림용)
const ROBOT_HALF_ANGLE_RAD = 0.5;

function svgEl(parent, tag, attrs = {}, text) {
  const n = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v);
  if (text !== undefined) n.textContent = text;
  if (parent) parent.append(n);
  return n;
}

/** 꼭짓점이 (0,0)인 부채꼴 path. 각도는 SVG 기준(rad, 시계 방향) */
function conePath(lengthPx, centerRad, halfRad) {
  const p = (a) => `${(lengthPx * Math.cos(a)).toFixed(1)},${(lengthPx * Math.sin(a)).toFixed(1)}`;
  return `M0,0 L${p(centerRad - halfRad)} A${lengthPx},${lengthPx} 0 0 1 ${p(centerRad + halfRad)} Z`;
}

/**
 * 현장 2D 지도.
 * onCamera(camId): CCTV 아이콘이나 로봇을 누르면 그 카메라 id 로 불린다 (없으면 클릭 안 됨).
 */
export function createSiteMap(config, { onCamera = null } = {}) {
  const W = L.size.width;
  const H = L.size.height;
  const X = (x) => MARGIN + x * PX_PER_M;
  const Y = (y) => MARGIN + (H - y) * PX_PER_M;

  const svg = svgEl(null, 'svg', {
    viewBox: `0 0 ${W * PX_PER_M + 2 * MARGIN} ${H * PX_PER_M + 2 * MARGIN}`,
    class: 'sitemap', preserveAspectRatio: 'xMidYMid meet',
  });

  // 바닥과 외벽 (서쪽 출입구는 비워 둔다)
  svgEl(svg, 'rect', { x: X(0), y: Y(H), width: W * PX_PER_M, height: H * PX_PER_M, rx: 6, class: 'map-floor' });
  const doorLo = L.door.y - L.door.width / 2;
  const doorHi = L.door.y + L.door.width / 2;
  svgEl(svg, 'path', {
    class: 'map-wall', 'stroke-width': WALL_M * PX_PER_M,
    d: `M${X(0)},${Y(doorHi)} L${X(0)},${Y(H)} L${X(W)},${Y(H)} L${X(W)},${Y(0)} L${X(0)},${Y(0)} L${X(0)},${Y(doorLo)}`,
  });
  svgEl(svg, 'text', { x: X(0) - 8, y: Y(L.door.y) + 4, class: 'map-note', 'text-anchor': 'end' }, '출입구');

  // 특수 구역
  const rw = L.robotWaiting;
  if (rw) {
    svgEl(svg, 'rect', { x: X(rw.x - rw.width / 2), y: Y(rw.y + rw.height / 2), width: rw.width * PX_PER_M, height: rw.height * PX_PER_M, class: 'map-wait' });
    svgEl(svg, 'text', { x: X(rw.x), y: Y(rw.y) + 5, class: 'map-area-label', 'text-anchor': 'middle' }, '로봇 대기');
  }
  svgEl(svg, 'text', { x: X(1), y: Y(1) + 5, class: 'map-area-label', 'text-anchor': 'middle' }, '폐기물 처리');

  // 바닥 표시선: 구역 외곽(노랑), 폐기물 구역(하늘), 이동선(주황 파선)
  const lines = svgEl(svg, 'g', { class: 'layer-lines' });
  for (const [kind, segs] of Object.entries(L.segments)) {
    if (kind === 'storage') continue; // 저장 칸은 아래에서 사각형으로 그린다
    for (const [x1, y1, x2, y2] of segs) {
      svgEl(lines, 'line', { x1: X(x1), y1: Y(y1), x2: X(x2), y2: Y(y2), class: `map-${kind}` });
    }
  }

  // 저장 칸 (탱크 상태를 칠한다)
  const bays = {};
  const injection = new Set(config.map.injectionBays);
  const emptyText = (id) => (injection.has(id) ? '주입 위치' : '비어 있음');
  for (const b of L.bays) {
    const g = svgEl(svg, 'g', { class: injection.has(b.id) ? 'bay bay-inject' : 'bay' });
    const rect = svgEl(g, 'rect', { x: X(b.x), y: Y(b.y + b.height), width: b.width * PX_PER_M, height: b.height * PX_PER_M, rx: 8, class: 'bay-box' });
    const fill = svgEl(g, 'rect', { x: X(b.x) + 6, y: Y(b.y) - 12, width: 0, height: 6, rx: 3, class: 'bay-fill' });
    svgEl(g, 'text', { x: X(b.x + b.width / 2), y: Y(b.y + b.height / 2) - 4, class: 'bay-id', 'text-anchor': 'middle' }, b.id);
    const sub = svgEl(g, 'text', { x: X(b.x + b.width / 2), y: Y(b.y + b.height / 2) + 16, class: 'bay-sub', 'text-anchor': 'middle' }, emptyText(b.id));
    bays[b.id] = { g, rect, fill, sub, b };
  }

  // 배관 (천장에서 내려와 N5·S5 옆에서 끝남), 밸브, 안전설비(토글)
  for (const [x1, y1, x2, y2] of L.pipes) {
    svgEl(svg, 'line', { x1: X(x1), y1: Y(y1), x2: X(x2), y2: Y(y2), class: 'map-pipe' });
  }
  for (const v of L.valves) {
    const g = svgEl(svg, 'g', { class: 'valve', transform: `translate(${X(v.x)},${Y(v.y)})` });
    svgEl(g, 'rect', { x: -9, y: -9, width: 18, height: 18, rx: 4, transform: 'rotate(45)' });
    svgEl(g, 'title', {}, `밸브 ${v.name}`);
  }
  const safety = svgEl(svg, 'g', { class: 'layer-safety' });
  for (const s of L.safety) {
    const kind = s.name.startsWith('EStop') ? 'estop' : s.name.startsWith('Extinguisher') || s.name.startsWith('Hydrant') ? 'fire' : 'info';
    const c = svgEl(safety, 'circle', { cx: X(s.x), cy: Y(s.y), r: kind === 'estop' ? 9 : 6, class: `safety-${kind}` });
    svgEl(c, 'title', {}, s.name);
  }

  // CCTV: 아이콘 + 시야 부채꼴. 시야는 그 CCTV 가 맡은 저장 칸들의 가운데를 향한다
  const cctvs = {};
  const bayById = Object.fromEntries(L.bays.map((b) => [b.id, b]));
  const cctvLayer = svgEl(svg, 'g', { class: 'layer-cctv' });
  for (const cam of config.cameras.filter((c) => c.kind === 'cctv' && c.pos)) {
    const targets = cam.zones.map((z) => bayById[z]).filter(Boolean);
    const tx = targets.length ? targets.reduce((a, b) => a + b.x + b.width / 2, 0) / targets.length : W / 2;
    const ty = targets.length ? targets.reduce((a, b) => a + b.y + b.height / 2, 0) / targets.length : H / 2;
    const angle = Math.atan2(Y(ty) - Y(cam.pos.y), X(tx) - X(cam.pos.x));
    const g = svgEl(cctvLayer, 'g', { class: 'cctv', transform: `translate(${X(cam.pos.x)},${Y(cam.pos.y)})` });
    svgEl(g, 'path', { d: conePath(CCTV_CONE_M * PX_PER_M, angle, CCTV_HALF_ANGLE_RAD), class: 'cctv-cone' });
    svgEl(g, 'circle', { r: 17, class: 'cctv-dot' });
    svgEl(g, 'text', { y: 6, 'text-anchor': 'middle', class: 'cctv-num' }, cam.id.replace(/\D/g, ''));
    svgEl(g, 'title', {}, cam.name);
    if (onCamera) {
      g.classList.add('clickable');
      g.addEventListener('click', () => onCamera(cam.id));
    }
    cctvs[cam.id] = g;
  }
  const robotCam = Object.fromEntries(config.cameras.filter((c) => c.kind === 'robot').map((c) => [c.robot, c.id]));

  // 누출 표시
  const leak = svgEl(svg, 'g', { class: 'leak hidden' });
  svgEl(leak, 'circle', { r: 34, class: 'leak-pulse' });
  svgEl(leak, 'circle', { r: 12, class: 'leak-dot' });

  // 로봇: 이동 경로 + 몸체(원) + 방향 표시 + 이름표
  const robots = {};
  const trailLayer = svgEl(svg, 'g');
  const robotLayer = svgEl(svg, 'g');
  for (const r of config.robots) {
    const trail = svgEl(trailLayer, 'polyline', { class: 'trail', stroke: r.color });
    const g = svgEl(robotLayer, 'g', { class: 'robot hidden' });
    const body = svgEl(g, 'g');
    // 로봇 카메라 시야 (그 카메라를 고르면 보인다). body 와 같이 돌아간다
    svgEl(body, 'path', { d: conePath(ROBOT_CONE_M * PX_PER_M, 0, ROBOT_HALF_ANGLE_RAD), class: 'robot-cone', fill: r.color });
    svgEl(body, 'circle', { r: ROBOT_RADIUS_M * PX_PER_M + 8, class: 'robot-halo', fill: r.color });
    svgEl(body, 'circle', { r: ROBOT_RADIUS_M * PX_PER_M, class: 'robot-body', fill: r.color });
    svgEl(body, 'path', { d: 'M 14 -11 L 30 0 L 14 11 Z', class: 'robot-heading' });
    const tag = svgEl(g, 'g', { class: 'robot-tag' });
    const tagBg = svgEl(tag, 'rect', { x: 0, y: -66, height: 24, rx: 12, fill: r.color });
    const tagText = svgEl(tag, 'text', { x: 0, y: -49, 'text-anchor': 'middle' }, r.name);
    // 운반 중인 탱크 (지게차가 들고 있을 때만 보임)
    const cargo = svgEl(g, 'g', { class: 'cargo hidden', transform: 'translate(26, 6)' });
    svgEl(cargo, 'rect', { x: 0, y: 0, width: 44, height: 34, rx: 6 });
    const cargoText = svgEl(cargo, 'text', { x: 22, y: 23, 'text-anchor': 'middle' }, '');
    robots[r.id] = { g, body, trail, tagBg, tagText, cargo, cargoText, points: [] };
    if (onCamera && robotCam[r.id]) {
      g.classList.add('clickable');
      g.addEventListener('click', () => onCamera(robotCam[r.id]));
    }
  }

  // 이름표 폭은 글자가 그려진 뒤에 잰다
  requestAnimationFrame(() => {
    for (const r of Object.values(robots)) {
      const w = r.tagText.getComputedTextLength() + 20;
      r.tagBg.setAttribute('width', w);
      r.tagBg.setAttribute('x', -w / 2);
    }
  });

  return {
    svg,
    /** 로봇 위치 (map 프레임 m, rad) */
    setPose(id, p) {
      const r = robots[id];
      if (!r) return;
      r.g.classList.remove('hidden');
      r.g.setAttribute('transform', `translate(${X(p.x)},${Y(p.y)})`);
      r.body.setAttribute('transform', `rotate(${(-p.yaw * 180) / Math.PI})`);
      const last = r.points[r.points.length - 1];
      if (!last || Math.hypot(p.x - last.x, p.y - last.y) >= config.map.trailMinStepM) {
        r.points.push({ x: p.x, y: p.y });
        if (r.points.length > config.map.trailMaxPoints) r.points.shift();
        r.trail.setAttribute('points', r.points.map((q) => `${X(q.x)},${Y(q.y)}`).join(' '));
      }
    },
    setStale(id, stale) {
      robots[id]?.g.classList.toggle('stale', stale);
    },
    clearTrails() {
      for (const r of Object.values(robots)) {
        r.points = [];
        r.trail.setAttribute('points', '');
      }
    },
    /** 탱크 목록을 그린다. t.zone = 저장 칸 id, 또는 로봇 id(그 로봇이 운반 중) */
    setTanks(tanks) {
      for (const r of Object.values(robots)) r.cargo.classList.add('hidden');
      // classList 로만 바꾼다 (누출 표시 bay-alert 를 지우지 않기 위해)
      for (const bay of Object.values(bays)) {
        bay.g.classList.remove('bay-tank', 'bay-valve-open');
        bay.sub.textContent = emptyText(bay.b.id);
        bay.fill.setAttribute('width', 0);
      }
      for (const t of tanks) {
        const carrier = robots[t.zone];
        if (carrier) {
          carrier.cargo.classList.remove('hidden');
          carrier.cargoText.textContent = t.id;
          continue;
        }
        const bay = bays[t.zone];
        if (!bay) continue;
        bay.g.classList.add('bay-tank');
        bay.g.classList.toggle('bay-valve-open', t.valve === 'OPEN');
        bay.sub.textContent = `탱크 ${t.id}${t.fill === null ? '' : ` · ${t.fill}%`}`;
        const maxW = bay.b.width * PX_PER_M - 12;
        bay.fill.setAttribute('width', t.fill === null ? 0 : (maxW * Math.max(0, Math.min(100, t.fill))) / 100);
      }
    },
    /** 누출 위치. null 이면 지운다 */
    setLeak(l) {
      for (const bay of Object.values(bays)) bay.g.classList.remove('bay-alert');
      if (!l) return leak.classList.add('hidden');
      bays[l.zone]?.g.classList.add('bay-alert');
      if (l.x !== null && l.y !== null) {
        leak.setAttribute('transform', `translate(${X(l.x)},${Y(l.y)})`);
        leak.classList.remove('hidden');
      }
    },
    /** 고른 카메라를 지도에 강조한다 (CCTV 시야 또는 로봇 시야) */
    selectCamera(camId) {
      for (const [id, g] of Object.entries(cctvs)) g.classList.toggle('selected', id === camId);
      for (const [robotId, r] of Object.entries(robots)) r.g.classList.toggle('cam-selected', robotCam[robotId] === camId);
    },
    showSafety(show) {
      safety.classList.toggle('hidden', !show);
    },
    showLines(show) {
      lines.classList.toggle('hidden', !show);
    },
  };
}
