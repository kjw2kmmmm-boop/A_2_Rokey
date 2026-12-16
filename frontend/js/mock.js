// ROS 없이 화면을 확인하기 위한 가짜 클라이언트. 주소 뒤에 ?mock=1 을 붙일 때만 쓰인다 (기본은 실제 rosbridge).
// RosClient 와 같은 인터페이스(subscribe, callService, status 이벤트)를 가지며, 실제 ROS 메시지 형식으로 데이터를 보낸다.
//
// 시나리오 (실제 창고 도면 12 x 7 m 기준, 흐름은 가정):
//   지게차가 빈 통을 집어 주입 위치(N5/S5, 배관 끝)로 옮김 → AMR+로봇팔이 밸브를 열어 주입 → 가득 차면 밸브 닫음
//   → 지게차가 가득 찬 통을 빈 보관 칸으로 옮김 → 반복. 45초쯤 보관 중인 통에서 누출 1회.
// 상단의 '신호 끊기' 버튼으로 토픽을 몇 초 끊어 '신호 끊김' 표시를 확인할 수 있다.
import { FACILITY_LAYOUT } from './facility_layout.js';
import { TANK_IDS } from './adapters.js';
import { quaternionFromYaw } from './common/geometry.js';

const TICK_MS = 100;
const SPEED_MPS = 0.9;
const CORRIDOR_Y = 3.5; // 중앙 통로 (m)
const INJECT_PER_TICK = 1.0; // 주입 속도 (%/tick) → 약 10초에 가득
const CUT_SEC = 6; // '신호 끊기' 버튼 한 번에 끊는 시간
const LEAK_AT_SEC = 45;
const LEAK_STAGE_SEC = 3;
// [단계, 설명, 작업 관리자 mode(SafetyStatus.msg), leak_phase]
const LEAK_STEPS = [
  ['detected', '', 1, 'ISOLATING'],
  ['approaching', '누출 앞으로 이동 중', 1, 'INSPECT_SOURCE'],
  ['checking', '손목 카메라로 확인 중', 1, 'INSPECT_SOURCE'],
  ['adjusting', '누출까지 정면 0.990 m, 청소 거리로 이동 중', 1, 'AWAIT_TOOL'],
  ['cleaning', '1회차 청소 중', 1, 'CLEANING'],
  ['rechecking', '1회차 청소 결과 확인 중', 1, 'CLEANING'],
  ['done', '청소 완료, 운영자 복구 승인 대기', 2, 'DONE'],
];
const LEAK_DIAMETER = { min: 0.1, default: 0.3, max: 0.8 }; // m
const MASTER_REST = [1, 6]; // 로봇 대기 구역
const LIFT_STANDBY_X = 9.0; // 지게차가 주입 중에 비켜서 기다리는 통로 위치

const bayById = Object.fromEntries(FACILITY_LAYOUT.bays.map((b) => [b.id, b]));

/** 칸 앞 접근 지점 (통로에서 칸 쪽으로 들어간 곳) */
function approach(bayId) {
  const b = bayById[bayId];
  const north = b.y > CORRIDOR_Y;
  return [b.x + b.width / 2, north ? b.y - 0.45 : b.y + b.height + 0.45];
}

export class MockRosClient extends EventTarget {
  /** 가짜 카메라 화면(mockcam.js)이 같은 세계를 그리도록 공개한다 */
  static current = null;

  constructor(config) {
    super();
    MockRosClient.current = this;
    this.config = config;
    this.connected = false;
    this.handlers = {}; // topic name → [cb]
    this.t = 0;
    this.cutUntil = {}; // key → 끊김이 끝나는 시각(초)
    this.injectAt = config.map.injectionBays;
    this.injectTurn = 0;
    this.leak = null;
    this.leakCount = 0;
    this.safety = { mode: 0, leak_phase: '', reason: '' };
    this.robots = {
      master: { x: MASTER_REST[0], y: MASTER_REST[1], yaw: -Math.PI / 2, queue: [], state: 'IDLE', task: '대기', battery: 86 },
      lift: { x: 11, y: CORRIDOR_Y, yaw: Math.PI, queue: [], state: 'IDLE', task: '대기', battery: 71 },
    };
    this.tanks = [
      { id: 'T1', zone: 'N1', state: 'STORED', fill: 100, valve: 'CLOSED' },
      { id: 'T2', zone: 'N3', state: 'STORED', fill: 100, valve: 'CLOSED' },
      { id: 'T3', zone: 'S2', state: 'EMPTY', fill: 0, valve: 'CLOSED' },
      { id: 'T4', zone: 'S4', state: 'EMPTY', fill: 0, valve: 'CLOSED' },
      { id: 'T5', zone: 'N2', state: 'STORED', fill: 100, valve: 'CLOSED' },
    ];
  }

  connect() {
    setTimeout(() => {
      this.connected = true;
      this.dispatchEvent(new CustomEvent('status', { detail: { connected: true, text: 'MOCK 모드 (가짜 데이터)' } }));
      this._planCycle();
      setInterval(() => this._tick(), TICK_MS);
    }, 300);
  }

  subscribe(name, type, cb) {
    (this.handlers[name] ||= []).push(cb);
  }

  /** 미리보기용: key('lift' | 'master' | 'tanks') 토픽을 sec 초 동안 끊는다 */
  cut(key, sec = CUT_SEC) {
    this.cutUntil[key] = this.t + sec;
  }

  cutRemaining(key) {
    return Math.max(0, (this.cutUntil[key] ?? 0) - this.t);
  }

  _emit(name, msg) {
    (this.handlers[name] || []).forEach((cb) => cb(msg));
  }

  // ── 작업 계획 ─────────────────────────────────────────
  // 각 로봇은 동작 큐를 가진다: go(목표) · wait(초) · until(조건) · run(함수)
  _go(robot, target, state, task) {
    robot.queue.push({ kind: 'go', target, state, task });
  }

  _planCycle() {
    const lift = this.robots.lift;
    const master = this.robots.master;
    let tank = this.tanks.find((t) => t.state === 'EMPTY');
    if (!tank) {
      // 빈 통이 없으면 보관 통 하나를 출하해 비운 것으로 친다 (미리보기 반복용)
      tank = this.tanks.find((t) => t.state === 'STORED' && t.zone !== this.leak?.zone);
      if (!tank) return;
      Object.assign(tank, { state: 'EMPTY', fill: 0 });
    }
    const inject = this.injectAt[this.injectTurn++ % this.injectAt.length];
    const flags = { liftClear: false, armDone: false };
    let dest = null;

    this._go(lift, () => approach(tank.zone), 'MOVING', `${tank.zone} 빈 통 ${tank.id} 가지러 이동`);
    lift.queue.push({ kind: 'wait', sec: 1, state: 'LOADING', task: `${tank.id} 들어 올리는 중` });
    lift.queue.push({ kind: 'run', fn: () => Object.assign(tank, { zone: 'lift', state: 'CARRYING' }) });
    this._go(lift, () => approach(inject), 'CARRYING', `${tank.id} → ${inject} 주입 위치로 운반`);
    lift.queue.push({ kind: 'wait', sec: 1, state: 'UNLOADING', task: `${tank.id} 내려놓는 중` });
    lift.queue.push({ kind: 'run', fn: () => Object.assign(tank, { zone: inject, state: 'WAITING' }) });
    this._go(lift, () => [LIFT_STANDBY_X, CORRIDOR_Y], 'MOVING', '주입 끝날 때까지 비켜서 대기');
    lift.queue.push({ kind: 'run', fn: () => (flags.liftClear = true) });
    lift.queue.push({ kind: 'until', cond: () => flags.armDone, state: 'WAITING', task: `${tank.id} 주입 대기` });
    this._go(lift, () => approach(inject), 'MOVING', `${inject} 가득 찬 ${tank.id} 가지러 이동`);
    lift.queue.push({ kind: 'wait', sec: 1, state: 'LOADING', task: `${tank.id} 들어 올리는 중` });
    lift.queue.push({
      kind: 'run',
      fn: () => {
        Object.assign(tank, { zone: 'lift', state: 'CARRYING' });
        dest = this._freeStorageBay();
      },
    });
    this._go(lift, () => approach(dest), 'CARRYING', `${tank.id} → 보관 칸으로 운반`);
    lift.queue.push({ kind: 'wait', sec: 1, state: 'UNLOADING', task: `${tank.id} 보관` });
    lift.queue.push({ kind: 'run', fn: () => Object.assign(tank, { zone: dest, state: 'STORED' }) });
    lift.queue.push({ kind: 'run', fn: () => this._planCycle() });

    master.queue.push({ kind: 'until', cond: () => flags.liftClear, state: 'IDLE', task: '대기' });
    this._go(master, () => approach(inject), 'MOVING', `${inject} 밸브로 이동`);
    master.queue.push({ kind: 'wait', sec: 1.5, state: 'VALVE', task: `${inject} 밸브 여는 중` });
    master.queue.push({ kind: 'run', fn: () => Object.assign(tank, { state: 'INJECTING', valve: 'OPEN' }) });
    master.queue.push({ kind: 'until', cond: () => tank.fill >= 100, state: 'MONITORING', task: `${tank.id} 주입 감시` });
    master.queue.push({ kind: 'wait', sec: 1.5, state: 'VALVE', task: `${inject} 밸브 닫는 중` });
    master.queue.push({ kind: 'run', fn: () => Object.assign(tank, { state: 'FULL', valve: 'CLOSED' }) });
    this._go(master, () => MASTER_REST, 'MOVING', '대기 구역으로 복귀');
    master.queue.push({ kind: 'run', fn: () => (flags.armDone = true) });
  }

  _freeStorageBay() {
    const used = new Set(this.tanks.map((t) => t.zone));
    const storage = FACILITY_LAYOUT.bays.map((b) => b.id).filter((id) => !this.injectAt.includes(id));
    return storage.find((id) => !used.has(id)) ?? storage[0];
  }

  /** 로봇 한 대의 동작 큐를 한 tick 진행한다 */
  _step(r) {
    const a = r.queue[0];
    if (!a) {
      r.state = 'IDLE';
      r.task = '대기';
      return;
    }
    if (a.state) r.state = a.state;
    if (a.task) r.task = a.task;
    if (a.kind === 'run') {
      r.queue.shift();
      a.fn();
    } else if (a.kind === 'wait') {
      a.left = (a.left ?? a.sec) - TICK_MS / 1000;
      if (a.left <= 0) r.queue.shift();
    } else if (a.kind === 'until') {
      if (a.cond()) r.queue.shift();
    } else if (a.kind === 'go') {
      // 통로(y=3.5)를 따라 이동: 통로로 나감 → 목표 x → 목표 y
      if (!a.pts) {
        const [tx, ty] = typeof a.target === 'function' ? a.target() : a.target;
        a.pts = [[r.x, CORRIDOR_Y], [tx, CORRIDOR_Y], [tx, ty]];
      }
      if (this._moveToward(r, a.pts[0])) a.pts.shift();
      if (!a.pts.length) r.queue.shift();
    }
  }

  /** 한 tick 만큼 목표점으로 이동. 도착하면 true */
  _moveToward(r, [tx, ty]) {
    const dx = tx - r.x;
    const dy = ty - r.y;
    const dist = Math.hypot(dx, dy);
    const step = (SPEED_MPS * TICK_MS) / 1000;
    if (dist <= step) {
      r.x = tx;
      r.y = ty;
      return true;
    }
    r.yaw = Math.atan2(dy, dx);
    r.x += (dx / dist) * step;
    r.y += (dy / dist) * step;
    return false;
  }

  _tick() {
    this.t += TICK_MS / 1000;
    const t = this.t;
    for (const r of Object.values(this.robots)) this._step(r);
    for (const tank of this.tanks) {
      if (tank.state === 'INJECTING') tank.fill = Math.min(100, tank.fill + INJECT_PER_TICK);
    }

    // 위치는 10Hz
    for (const robot of this.config.robots) {
      const r = this.robots[robot.id];
      if (!r || this.cutRemaining(robot.id) > 0) continue;
      this._emit(robot.poseTopic.name, { header: { frame_id: 'map' }, pose: { position: { x: r.x, y: r.y, z: 0 }, orientation: quaternionFromYaw(r.yaw) } });
    }

    // 상태·탱크는 2Hz
    if (Math.round(t * 10) % 5 !== 0) return;
    const T = this.config.topics;
    for (const robot of this.config.robots) {
      const r = this.robots[robot.id];
      if (!r || this.cutRemaining(robot.id) > 0) continue;
      r.battery = Math.max(12, r.battery - 0.01);
      this._emit(robot.stateTopic.name, { data: JSON.stringify({ state: r.state, task: r.task, battery: Math.round(r.battery) }) });
    }
    if (this.cutRemaining('tanks') <= 0) {
      // 5-3 실측 경로: /facility/tank_state(8기)·station_state(A·B)를 실제
      // 메시지 형식으로 보낸다. 구 /tank_status(JSON String)는 더 이상 안 쓴다.
      const nowMs = Date.now();
      const stamp = { sec: Math.floor(nowMs / 1000), nanosec: (nowMs % 1000) * 1e6 };
      const phaseByState = { EMPTY: 1, WAITING: 1, INJECTING: 3, FULL: 4, CARRYING: 2, STORED: 6, DONE: 6 };
      const zoneToTank = { N1: 'N_1', N2: 'N_2', N3: 'N_3', S1: 'S_1', S2: 'S_2' };
      const phaseById = Object.fromEntries(TANK_IDS.map((id) => [id, 1]));
      const volumeById = {};
      const locationById = Object.fromEntries(TANK_IDS.map((id) => [id, id]));
      for (const x of this.tanks) {
        const id = zoneToTank[x.zone];
        if (!id) continue;
        phaseById[id] = phaseByState[x.state] ?? 0;
        volumeById[id] = Math.round((x.fill / 100) * 900 * 10) / 10;
        if (x.state === 'INJECTING' || x.state === 'CARRYING') locationById[id] = 'A';
      }
      for (const id of TANK_IDS) {
        this._emit(T.tankState.name, {
          header: { stamp }, tank_id: id, location: locationById[id],
          phase: phaseById[id], volume_l: volumeById[id] ?? NaN, mass_kg: NaN,
        });
      }
      const injecting = this.tanks.find((x) => x.state === 'INJECTING');
      this._emit(T.stationState.name, {
        header: { stamp }, station_id: 'A', supply_flow: injecting ? 2 : 1,
        pipe_state: injecting ? 2 : 1, tank_id: injecting ? (zoneToTank[injecting.zone] ?? '') : '',
        volume_l: injecting ? Math.round((injecting.fill / 100) * 900 * 10) / 10 : NaN,
        remaining_fill_sec: NaN,
      });
      this._emit(T.stationState.name, {
        header: { stamp }, station_id: 'B', supply_flow: 1, pipe_state: 1,
        tank_id: '', volume_l: NaN, remaining_fill_sec: NaN,
      });
    }

    // 누출: 보관 중인 통 하나에서 1회 자동으로, 그 밖에는 '누출 시험' 버튼으로
    if (Math.round((t - LEAK_AT_SEC) * 10) === 0 && !this.leak) {
      const tank = this.tanks.find((x) => x.state === 'STORED' && bayById[x.zone]);
      if (tank) this._startLeak(tank.zone, LEAK_DIAMETER.default);
    }
    this._stepLeak();
    this._emit(T.safetyStatus.name, { run_state: 'RUNNING', recovery_blocker: '', ...this.safety });
    this._emit(T.leakScenario.name, {
      data: JSON.stringify({
        connected: true, diameter: LEAK_DIAMETER,
        tanks: FACILITY_LAYOUT.bays.map((bay) => ({ id: bay.id, name: `${bay.id} 칸` })),
        active: this.leak && { tank_id: this.leak.zone, leaking: false, x: this.leak.x, y: this.leak.y, diameter_m: this.leak.diameter },
      }),
    });
  }

  _startLeak(zone, diameter) {
    const [x, y] = approach(zone);
    this.leak = { event_id: ++this.leakCount, zone, x, y, source: 'cctv', diameter, startedAt: this.t, step: -1 };
  }

  /** 누출 대응 단계를 LEAK_STAGE_SEC 초마다 하나씩 진행한다 */
  _stepLeak() {
    if (!this.leak) return;
    const step = Math.floor((this.t - this.leak.startedAt) / LEAK_STAGE_SEC);
    if (step === this.leak.step || step >= LEAK_STEPS.length) return;
    this.leak.step = step;
    const { event_id, zone, x, y, source } = this.leak;
    const [stage, message, mode, phase] = LEAK_STEPS[step];
    this.safety = { mode, leak_phase: phase, reason: '누출 감지' };
    this._emit(this.config.topics.leakEvent.name, { data: JSON.stringify({ event_id, zone, x, y, source, stage, message }) });
    if (stage === 'done') this.leak = null;
  }

  callService(name, type, request, timeoutMs) {
    const S = this.config.services;
    return new Promise((resolve, reject) => {
      if (!this.connected) return reject(new Error('연결되어 있지 않습니다'));
      setTimeout(() => {
        if (name === S.history.name) {
          resolve({
            records: [
              { time: '2026-12-10 09:12', zone: 'N3', type: '누출', result: '완료' },
              { time: '2026-12-10 10:40', zone: 'N5', type: '주입', result: '완료' },
              { time: '2026-12-10 11:05', zone: 'N4', type: '청소', result: '재작업' },
              { time: '2026-12-10 13:20', zone: 'S1', type: '적재', result: '완료' },
            ].filter((r) => (!request.zone || r.zone === request.zone) && (!request.type || r.type === request.type)),
          });
        } else if (name === S.injectLeak.name) {
          const ok = !this.leak && !!bayById[request.tank_id];
          if (ok) this._startLeak(request.tank_id, request.diameter_m);
          resolve({ success: ok, message: ok ? `${request.tank_id} 칸 앞에 누출 시작` : '이미 누출이 있거나 모르는 탱크입니다' });
        } else {
          if (name === S.clearLeak.name) this.leak = null;
          if ([S.clearLeak, S.approveRecovery, S.reset].some((x) => x.name === name)) this.safety = { mode: 0, leak_phase: '', reason: '' };
          resolve({ success: true, message: `MOCK: ${name} 처리됨` });
        }
      }, Math.min(400, timeoutMs));
    });
  }
}

/** 미리보기 전용 '신호 끊기' 버튼 묶음. 누르면 그 토픽을 CUT_SEC 초 동안 보내지 않는다 */
export function createMockControls(client) {
  const box = document.createElement('div');
  box.className = 'mock-controls';
  const label = document.createElement('span');
  label.className = 'muted small';
  label.textContent = '신호 끊기 테스트';
  box.append(label);
  const items = [['lift', '지게차'], ['master', 'AMR'], ['tanks', '탱크']];
  for (const [key, name] of items) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'btn btn-ghost btn-sm';
    b.dataset.cut = key;
    b.title = `${name} 데이터를 ${CUT_SEC}초 동안 끊습니다`;
    b.textContent = name;
    b.addEventListener('click', () => client.cut(key));
    setInterval(() => {
      const left = client.cutRemaining(key);
      b.textContent = left > 0 ? `${name} 끊김 ${Math.ceil(left)}초` : name;
      b.classList.toggle('btn-cut', left > 0);
    }, 200);
    box.append(b);
  }
  return box;
}
