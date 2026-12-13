// 미리보기(?mock=1) 전용 가짜 카메라 화면. 실제 영상 대신 캔버스에 그린다.
// - CCTV: 천장에서 비스듬히 내려다본 창고 일부 (가짜 세계의 로봇·탱크·누출이 지도와 똑같이 움직인다)
// - 로봇 카메라(kind 'robot'): 그 로봇 위치·방향에서 앞을 본 1인칭 화면 (지게차는 포크, AMR 은 그리퍼가 보인다)
import { FACILITY_LAYOUT as L } from './facility_layout.js';
import { MockRosClient } from './mock.js';

const W = 640;
const H = 400;
const FPS = 12;

// CCTV 가 비추는 영역 (map 프레임 m). config.js 의 cameras[].zones 와 맞춘 가정값
const CCTV_VIEW = {
  cctv1: { x0: 0, x1: 6.6, y0: 3.0, y1: 7 },
  cctv2: { x0: 5.4, x1: 12, y0: 3.0, y1: 7 },
  cctv3: { x0: 0, x1: 6.6, y0: 0, y1: 4.0 },
  cctv4: { x0: 5.4, x1: 12, y0: 0, y1: 4.0 },
};
const ROBOT_COLORS = { master: '#2563eb', lift: '#ea580c' };

/** 카메라 id 에 맞는 가짜 영상 캔버스. 화면에서 빠지면 그리기를 멈춘다 */
export function createMockFeed(cam) {
  const canvas = document.createElement('canvas');
  canvas.width = W;
  canvas.height = H;
  const ctx = canvas.getContext('2d');
  const draw = cam.kind === 'robot' ? (c, w, t) => drawRobotCam(c, w, t, cam)
    : CCTV_VIEW[cam.id] ? (c, w, t) => drawCctv(c, w, t, cam) : drawNoSignal;
  let last = 0;
  const loop = (now) => {
    if (last !== 0 && !canvas.isConnected) return; // 화면에서 사라짐
    // 숨은 탭의 캔버스는 그리지 않는다 (offsetParent 가 null)
    if (now - last >= 1000 / FPS && (last === 0 || canvas.offsetParent !== null)) {
      last = now;
      const world = MockRosClient.current;
      if (world) draw(ctx, world, now / 1000);
    }
    requestAnimationFrame(loop);
  };
  requestAnimationFrame(loop);
  return canvas;
}

function overlay(ctx, title) {
  ctx.fillStyle = 'rgba(0,0,0,.45)';
  ctx.fillRect(0, H - 26, W, 26);
  ctx.fillStyle = '#e2e8f0';
  ctx.font = '14px monospace';
  ctx.fillText(`${title}   ${new Date().toLocaleString()}`, 10, H - 9);
  ctx.fillStyle = '#ef4444';
  ctx.beginPath();
  ctx.arc(W - 52, H - 13, 5, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = '#e2e8f0';
  ctx.fillText('REC', W - 42, H - 9);
}

function grain(ctx) {
  // 카메라 느낌용 주사선
  ctx.fillStyle = 'rgba(255,255,255,.025)';
  for (let y = 0; y < H; y += 3) ctx.fillRect(0, y, W, 1);
}

function drawNoSignal(ctx) {
  ctx.fillStyle = '#0b1120';
  ctx.fillRect(0, 0, W, H);
}

/** CCTV: 비스듬한 시점 (위쪽이 멀다) */
function drawCctv(ctx, world, time, cam) {
  const v = CCTV_VIEW[cam.id];
  // map(m) → 화면. y 가 멀수록(위로) 좁아지는 간단한 원근
  const P = (x, y, z = 0) => {
    const ny = (y - v.y0) / (v.y1 - v.y0); // 0 가까움 → 1 멀다
    const scale = 1 - 0.32 * ny;
    const nx = (x - (v.x0 + v.x1) / 2) / (v.x1 - v.x0);
    return [W / 2 + nx * W * 1.05 * scale, H - 40 - ny * (H - 90) - z * 70 * scale];
  };
  const poly = (pts, fill, stroke, lw = 1) => {
    ctx.beginPath();
    pts.forEach(([x, y, z], i) => {
      const [px, py] = P(x, y, z);
      if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py);
    });
    ctx.closePath();
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw; ctx.stroke(); }
  };

  ctx.fillStyle = '#1e2633';
  ctx.fillRect(0, 0, W, H);
  poly([[v.x0, v.y0], [v.x1, v.y0], [v.x1, v.y1], [v.x0, v.y1]], '#8a929c');

  // 바닥선
  ctx.lineCap = 'round';
  const lineColor = { zone: '#e9b949', route: 'rgba(234,120,40,.7)', waste: '#38bdf8' };
  for (const [kind, segs] of Object.entries(L.segments)) {
    if (!lineColor[kind]) continue;
    ctx.strokeStyle = lineColor[kind];
    ctx.lineWidth = 3;
    for (const [x1, y1, x2, y2] of segs) {
      const [a, b] = P(x1, y1);
      const [c, d] = P(x2, y2);
      ctx.beginPath();
      ctx.moveTo(a, b);
      ctx.lineTo(c, d);
      ctx.stroke();
    }
  }

  // 그릴 물체를 먼 것부터 (y 큰 것부터)
  const items = [];
  const bays = Object.fromEntries(L.bays.map((b) => [b.id, b]));
  for (const t of world.tanks) {
    let x;
    let y;
    if (bays[t.zone]) {
      x = bays[t.zone].x + bays[t.zone].width / 2;
      y = bays[t.zone].y + bays[t.zone].height / 2;
    } else if (world.robots[t.zone]) {
      ({ x, y } = world.robots[t.zone]);
    } else continue;
    items.push({ y, draw: () => drawTank(t, x, y, world.robots[t.zone] ? 0.35 : 0) });
  }
  for (const [id, r] of Object.entries(world.robots)) {
    items.push({ y: r.y + 0.01, draw: () => drawRobot(id, r) });
  }
  if (world.leak) items.push({ y: world.leak.y + 1, draw: () => drawLeak(world.leak, time) });
  items.sort((a, b) => b.y - a.y).forEach((it) => it.draw());

  function drawTank(t, x, y, lift) {
    // IBC 탱크: 1.0 x 1.2 m 철제 케이지 + 흰 통
    const hw = 0.45;
    const hd = 0.4;
    const h = 1.0;
    const z0 = lift;
    poly([[x - hw, y - hd, z0], [x + hw, y - hd, z0], [x + hw, y - hd, z0 + h], [x - hw, y - hd, z0 + h]], '#e5e7eb', '#475569', 2);
    poly([[x - hw, y - hd, z0 + h], [x + hw, y - hd, z0 + h], [x + hw, y + hd, z0 + h], [x - hw, y + hd, z0 + h]], '#f8fafc', '#475569', 2);
    // 내용물 높이
    const fill = (t.fill / 100) * h * 0.9;
    if (fill > 0) poly([[x - hw + 0.04, y - hd, z0], [x + hw - 0.04, y - hd, z0], [x + hw - 0.04, y - hd, z0 + fill], [x - hw + 0.04, y - hd, z0 + fill]], 'rgba(180,120,30,.55)');
    // 케이지 줄
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 1.5;
    for (let i = 1; i < 4; i++) {
      const [a, b] = P(x - hw + (2 * hw * i) / 4, y - hd, z0);
      const [c, d] = P(x - hw + (2 * hw * i) / 4, y - hd, z0 + h);
      ctx.beginPath();
      ctx.moveTo(a, b);
      ctx.lineTo(c, d);
      ctx.stroke();
    }
    const [lx, ly] = P(x, y - hd, z0 + h * 0.5);
    ctx.fillStyle = '#0f172a';
    ctx.font = 'bold 15px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(t.id, lx, ly);
    ctx.textAlign = 'start';
  }

  function drawRobot(id, r) {
    const color = ROBOT_COLORS[id] ?? '#94a3b8';
    const s = 0.4;
    poly([[r.x - s, r.y - s, 0], [r.x + s, r.y - s, 0], [r.x + s, r.y - s, 0.35], [r.x - s, r.y - s, 0.35]], color, '#0f172a', 1.5);
    poly([[r.x - s, r.y - s, 0.35], [r.x + s, r.y - s, 0.35], [r.x + s, r.y + s, 0.35], [r.x - s, r.y + s, 0.35]], shade(color), '#0f172a', 1.5);
    if (id === 'master') {
      // 로봇팔
      const [a, b] = P(r.x, r.y, 0.35);
      const [c, d] = P(r.x + 0.1, r.y, 1.1);
      ctx.strokeStyle = '#e2e8f0';
      ctx.lineWidth = 7;
      ctx.beginPath();
      ctx.moveTo(a, b);
      ctx.lineTo(c, d);
      ctx.stroke();
    } else {
      // 지게차 마스트
      const [a, b] = P(r.x - 0.3, r.y - s, 0.35);
      const [c, d] = P(r.x - 0.3, r.y - s, 1.4);
      const [e, f] = P(r.x + 0.3, r.y - s, 0.35);
      const [g, h] = P(r.x + 0.3, r.y - s, 1.4);
      ctx.strokeStyle = '#334155';
      ctx.lineWidth = 4;
      ctx.beginPath();
      ctx.moveTo(a, b);
      ctx.lineTo(c, d);
      ctx.moveTo(e, f);
      ctx.lineTo(g, h);
      ctx.stroke();
    }
  }

  function drawLeak(leak, t) {
    const pulse = 1 + 0.08 * Math.sin(t * 3);
    const [cx, cy] = P(leak.x, leak.y);
    ctx.fillStyle = 'rgba(60,35,10,.75)';
    ctx.beginPath();
    ctx.ellipse(cx, cy, 60 * pulse, 18 * pulse, 0, 0, Math.PI * 2);
    ctx.fill();
  }

  grain(ctx);
  overlay(ctx, cam.name);
}

// 로봇 카메라 설정 (그림용 가정값): 카메라 높이(m), 로봇 중심에서 앞쪽 거리(m), 시야각
const ROBOT_CAM = {
  master: { z: 1.1, ahead: 0, name: 'AMR + 로봇팔' },
  lift: { z: 1.4, ahead: -0.35, name: '지게차' },
};
const FOCAL_PX = W / 2 / Math.tan((38 * Math.PI) / 180);
const NEAR_M = 0.15;
const HORIZON_PX = H * 0.4;
const ROOM_H_M = 3.0;

/** 로봇 카메라: 로봇 위치·방향에서 앞을 본 간단한 3D 화면 */
function drawRobotCam(ctx, world, time, cam) {
  const robot = world.robots[cam.robot];
  if (!robot) return drawNoSignal(ctx);
  const rc = ROBOT_CAM[cam.robot] ?? ROBOT_CAM.master;
  const cos = Math.cos(robot.yaw);
  const sin = Math.sin(robot.yaw);
  const cx = robot.x + cos * rc.ahead;
  const cy = robot.y + sin * rc.ahead;

  // map(m) → 카메라 좌표 [앞, 왼쪽, 높이]
  const toCam = ([x, y, z = 0]) => {
    const dx = x - cx;
    const dy = y - cy;
    return [dx * cos + dy * sin, -dx * sin + dy * cos, z];
  };
  const project = ([f, l, z]) => [W / 2 - (l / f) * FOCAL_PX, HORIZON_PX + ((rc.z - z) / f) * FOCAL_PX];
  // 카메라 바로 앞(NEAR) 뒤쪽은 잘라낸다
  const clip = (pts) => {
    const out = [];
    for (let i = 0; i < pts.length; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % pts.length];
      if (a[0] >= NEAR_M) out.push(a);
      if ((a[0] >= NEAR_M) !== (b[0] >= NEAR_M)) {
        const t = (NEAR_M - a[0]) / (b[0] - a[0]);
        out.push([NEAR_M, a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]);
      }
    }
    return out;
  };
  const poly = (worldPts, fill, stroke, lw = 1) => {
    const pts = clip(worldPts.map(toCam));
    if (pts.length < 3) return;
    ctx.beginPath();
    pts.map(project).forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
    ctx.closePath();
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw; ctx.stroke(); }
  };
  const line = (p1, p2, color, lw) => {
    let a = toCam(p1);
    let b = toCam(p2);
    if (a[0] < NEAR_M && b[0] < NEAR_M) return;
    const cut = (u, v) => {
      const t = (NEAR_M - u[0]) / (v[0] - u[0]);
      return [NEAR_M, u[1] + t * (v[1] - u[1]), u[2] + t * (v[2] - u[2])];
    };
    if (a[0] < NEAR_M) a = cut(a, b);
    if (b[0] < NEAR_M) b = cut(b, a);
    const [x1, y1] = project(a);
    const [x2, y2] = project(b);
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
  };
  const dist = (x, y) => Math.hypot(x - cx, y - cy);
  // 상자 (x, y 가운데, 반폭 hw·hd, 높이 z0~z1): 먼 면부터 그린다
  const box = (x, y, hw, hd, z0, z1, side, top, edge) => {
    const c = [[x - hw, y - hd], [x + hw, y - hd], [x + hw, y + hd], [x - hw, y + hd]];
    const faces = c.map((p, i) => {
      const q = c[(i + 1) % 4];
      return { d: dist((p[0] + q[0]) / 2, (p[1] + q[1]) / 2), pts: [[...p, z0], [...q, z0], [...q, z1], [...p, z1]] };
    });
    faces.sort((a, b) => b.d - a.d).forEach((f) => poly(f.pts, side, edge, 1.5));
    if (rc.z > z1) poly(c.map((p) => [...p, z1]), top, edge, 1.5);
  };

  // 천장 · 바닥
  ctx.fillStyle = '#2a3140';
  ctx.fillRect(0, 0, W, H);
  const W_M = L.size.width;
  const H_M = L.size.height;
  poly([[0, 0], [W_M, 0], [W_M, H_M], [0, H_M]], '#8a929c');

  // 벽 (서쪽 출입구는 비움). 먼 벽부터
  const doorLo = L.door.y - L.door.width / 2;
  const doorHi = L.door.y + L.door.width / 2;
  const walls = [[0, 0, W_M, 0], [W_M, 0, W_M, H_M], [W_M, H_M, 0, H_M], [0, H_M, 0, doorHi], [0, doorLo, 0, 0]];
  walls
    .map(([x1, y1, x2, y2]) => ({ d: dist((x1 + x2) / 2, (y1 + y2) / 2), x1, y1, x2, y2 }))
    .sort((a, b) => b.d - a.d)
    .forEach((w) => poly([[w.x1, w.y1, 0], [w.x2, w.y2, 0], [w.x2, w.y2, ROOM_H_M], [w.x1, w.y1, ROOM_H_M]], w.x1 === w.x2 ? '#b6bfcc' : '#c9d1dc', '#64748b'));

  // 바닥선, 저장 칸 테두리
  const lineColor = { zone: '#e9b949', route: 'rgba(234,120,40,.8)', waste: '#38bdf8', storage: '#cbd5e1' };
  for (const [kind, segs] of Object.entries(L.segments)) {
    for (const [x1, y1, x2, y2] of segs) line([x1, y1, 0], [x2, y2, 0], lineColor[kind] ?? '#cbd5e1', 2);
  }

  // 물체: 탱크, 다른 로봇, 밸브, 누출. 먼 것부터
  const items = [];
  const bays = Object.fromEntries(L.bays.map((b) => [b.id, b]));
  for (const t of world.tanks) {
    if (t.zone === cam.robot) continue; // 내가 들고 있는 탱크는 아래 겹쳐 그리기에서
    let p;
    let z0 = 0;
    if (bays[t.zone]) p = { x: bays[t.zone].x + bays[t.zone].width / 2, y: bays[t.zone].y + bays[t.zone].height / 2 };
    else if (world.robots[t.zone]) {
      p = world.robots[t.zone];
      z0 = 0.35;
    } else continue;
    const fillTop = z0 + (t.fill / 100) * 0.9;
    items.push({
      d: dist(p.x, p.y),
      draw: () => {
        box(p.x, p.y, 0.45, 0.4, z0, z0 + 1.0, '#e5e7eb', '#f8fafc', '#475569');
        if (t.fill > 0) box(p.x, p.y, 0.452, 0.402, z0, fillTop, 'rgba(180,120,30,.45)', 'rgba(180,120,30,.45)', null);
      },
    });
  }
  for (const [id, r] of Object.entries(world.robots)) {
    if (id === cam.robot) continue;
    const color = ROBOT_COLORS[id] ?? '#94a3b8';
    items.push({
      d: dist(r.x, r.y),
      draw: () => {
        box(r.x, r.y, 0.4, 0.4, 0, 0.35, color, shade(color), '#0f172a');
        box(r.x, r.y, 0.06, 0.06, 0.35, id === 'lift' ? 1.5 : 1.1, '#334155', '#475569', null);
      },
    });
  }
  for (const v of L.valves) items.push({ d: dist(v.x, v.y), draw: () => box(v.x, v.y, 0.09, 0.09, 0.9, 1.1, '#7c3aed', '#a78bfa', '#4c1d95') });
  if (world.leak) {
    const { x, y } = world.leak;
    const k = 1 + 0.06 * Math.sin(time * 3);
    const ring = Array.from({ length: 16 }, (_, i) => [x + 0.7 * k * Math.cos((i * Math.PI) / 8), y + 0.45 * k * Math.sin((i * Math.PI) / 8), 0.01]);
    items.push({ d: dist(x, y) + 1, draw: () => poly(ring, 'rgba(60,35,10,.8)') });
  }
  items.sort((a, b) => b.d - a.d).forEach((it) => it.draw());

  // 로봇 자기 몸 (화면 아래에 겹쳐 그림)
  const carried = world.tanks.find((t) => t.zone === cam.robot);
  if (cam.robot === 'lift') drawForks(ctx, carried);
  else drawGripper(ctx, robot, time);

  // 상태 표시
  ctx.fillStyle = 'rgba(0,0,0,.5)';
  ctx.fillRect(10, 44, 300, 52);
  ctx.fillStyle = '#e2e8f0';
  ctx.font = 'bold 15px sans-serif';
  ctx.fillText(`${rc.name} · ${robot.state}`, 20, 65);
  ctx.font = '13px sans-serif';
  ctx.fillText(robot.task, 20, 85);
  ctx.strokeStyle = 'rgba(255,255,255,.55)';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(W / 2 - 12, HORIZON_PX);
  ctx.lineTo(W / 2 + 12, HORIZON_PX);
  ctx.moveTo(W / 2, HORIZON_PX - 12);
  ctx.lineTo(W / 2, HORIZON_PX + 12);
  ctx.stroke();
  grain(ctx);
  overlay(ctx, cam.name);
}

/** 지게차 포크 + 들고 있는 탱크 (앞이 가려진다) */
function drawForks(ctx, carried) {
  if (carried) {
    const x0 = W * 0.2;
    const x1 = W * 0.8;
    const y0 = H * 0.52;
    ctx.fillStyle = '#e5e7eb';
    ctx.fillRect(x0, y0, x1 - x0, H - y0);
    const fillH = (carried.fill / 100) * (H - y0);
    ctx.fillStyle = 'rgba(180,120,30,.5)';
    ctx.fillRect(x0, H - fillH, x1 - x0, fillH);
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 4;
    for (let i = 0; i <= 5; i++) {
      const x = x0 + ((x1 - x0) * i) / 5;
      ctx.beginPath();
      ctx.moveTo(x, y0);
      ctx.lineTo(x, H);
      ctx.stroke();
    }
    ctx.strokeRect(x0, y0, x1 - x0, H - y0);
    ctx.fillStyle = '#0f172a';
    ctx.font = 'bold 26px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(`탱크 ${carried.id}`, W / 2, y0 + 50);
    ctx.textAlign = 'start';
  }
  ctx.fillStyle = '#1f2937';
  ctx.beginPath();
  ctx.moveTo(W * 0.24, H);
  ctx.lineTo(W * 0.31, H * 0.78);
  ctx.lineTo(W * 0.36, H * 0.78);
  ctx.lineTo(W * 0.34, H);
  ctx.moveTo(W * 0.76, H);
  ctx.lineTo(W * 0.69, H * 0.78);
  ctx.lineTo(W * 0.64, H * 0.78);
  ctx.lineTo(W * 0.66, H);
  ctx.fill();
}

/** AMR 그리퍼. 밸브 작업 중에는 밸브 손잡이를 가까이 보여 준다 */
function drawGripper(ctx, robot, time) {
  if (robot.state === 'VALVE') {
    const cx = W / 2;
    const cy = H / 2 + 10;
    ctx.fillStyle = 'rgba(15,23,42,.35)';
    ctx.fillRect(0, 0, W, H);
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(time * 1.2);
    ctx.strokeStyle = '#7c3aed';
    ctx.lineWidth = 16;
    ctx.beginPath();
    ctx.arc(0, 0, 110, 0, Math.PI * 2);
    ctx.stroke();
    ctx.lineWidth = 10;
    for (let i = 0; i < 3; i++) {
      ctx.rotate((Math.PI * 2) / 3);
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(110, 0);
      ctx.stroke();
    }
    ctx.restore();
    ctx.fillStyle = '#a78bfa';
    ctx.font = 'bold 16px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('밸브 조작 중', cx, cy + 150);
    ctx.textAlign = 'start';
  }
  ctx.fillStyle = '#334155';
  ctx.fillRect(W / 2 - 170, H - 120, 46, 120);
  ctx.fillRect(W / 2 + 124, H - 120, 46, 120);
  ctx.fillStyle = '#475569';
  ctx.fillRect(W / 2 - 180, H - 30, 360, 30);
}

function shade(hex) {
  const n = parseInt(hex.slice(1), 16);
  const f = (v) => Math.min(255, Math.round(v * 1.25));
  return `rgb(${f(n >> 16)}, ${f((n >> 8) & 255)}, ${f(n & 255)})`;
}
