// ROS 메시지 → 화면용 데이터 변환. 메시지 형식이 바뀌면 이 파일만 고친다.
// 화면 코드(views/)는 ROS 메시지 구조를 직접 보지 않는다.
import { yawFromQuaternion } from './common/geometry.js';

/** std_msgs/String 의 data(JSON 문자열)를 객체로. 깨진 JSON 이면 null */
function parseJsonString(msg) {
  try {
    return JSON.parse(msg.data);
  } catch (e) {
    console.warn('JSON 파싱 실패:', msg && msg.data, e);
    return null;
  }
}

/** PoseStamped → { x, y, yaw } (m, rad) */
export function toRobotPose(msg) {
  const p = msg.pose.position;
  const q = msg.pose.orientation;
  return { x: p.x, y: p.y, yaw: yawFromQuaternion(q) };
}

/** 예시 형식: {"state":"MOVING","task":"주입","battery":82} */
export function toRobotState(msg) {
  const d = parseJsonString(msg);
  if (!d) return null;
  return { state: String(d.state ?? '-'), task: String(d.task ?? '-'), battery: d.battery ?? null };
}

/** 탱크 상태 코드 → 화면 글자 (임시 코드, 인터페이스 확정 시 맞춘다). 모르는 코드는 그대로 보여준다 */
export const TANK_STATE_LABELS = {
  EMPTY: '빈 통', WAITING: '주입 대기', INJECTING: '주입 중', FULL: '주입 완료',
  CARRYING: '운반 중', STORED: '보관', DONE: '완료',
};

/** 예시 형식: {"tanks":[{"id":"A","state":"INJECTING","fill":70,"valve":"OPEN","zone":"A"}]} */
export function toTanks(msg) {
  const d = parseJsonString(msg);
  if (!d || !Array.isArray(d.tanks)) return null;
  return d.tanks.map((t) => ({
    id: String(t.id),
    state: String(t.state ?? '-'),
    fill: Number.isFinite(t.fill) ? t.fill : null,
    valve: String(t.valve ?? '-'),
    zone: String(t.zone ?? '-'),
  }));
}

/** 누출 대응 단계 (화면 표시 순서) */
export const LEAK_STAGES = [
  { id: 'detected', label: '누출 감지' },
  { id: 'valve_closed', label: '밸브 잠금' },
  { id: 'approaching', label: '이동' },
  { id: 'checking', label: '확인' },
  { id: 'adjusting', label: '거리 조정' },
  { id: 'cleaning', label: '청소' },
  { id: 'rechecking', label: '재확인' },
  { id: 'done', label: '완료' },
];

/** 예시 형식: {"event_id":12,"zone":"C","x":24.1,"y":13.5,"source":"cctv","stage":"cleaning"}
 *  stage: LEAK_STAGES 의 id | rework(다시 청소) | failed(대응 실패, 로봇 정지). camera_id·message 는 없을 수 있다 */
export function toLeakEvent(msg) {
  const d = parseJsonString(msg);
  if (!d || d.zone === undefined) return null;
  return {
    eventId: d.event_id ?? null,
    zone: String(d.zone),
    x: Number.isFinite(d.x) ? d.x : null,
    y: Number.isFinite(d.y) ? d.y : null,
    source: String(d.source ?? '-'),
    stage: String(d.stage ?? 'detected'),
    cameraId: d.camera_id ?? null,
    message: String(d.message ?? ''),
  };
}

/** SafetyStatus.msg 의 MODE_* 순서와 같다 */
const SAFETY_MODE_LABELS = ['정상', '누출 대응 중', '복구 승인 대기', '정지 (HOLD)', '비상정지'];
const LEAK_PHASE_LABELS = {
  ISOLATING: '공급 차단', INSPECT_SOURCE: '누출원 확인', AWAIT_TOOL: '청소 준비', CLEANING: '청소', DONE: '청소 끝',
};

/** solvent_interfaces/SafetyStatus → 화면용 상태 */
export function toSafetyStatus(msg) {
  return {
    mode: msg.mode,
    modeLabel: SAFETY_MODE_LABELS[msg.mode] ?? `알 수 없음 (${msg.mode})`,
    runState: String(msg.run_state || '-'),
    phaseLabel: LEAK_PHASE_LABELS[msg.leak_phase] ?? (msg.leak_phase || '-'),
    reason: String(msg.reason ?? ''),
    blocker: String(msg.recovery_blocker ?? ''),
  };
}

/** 누출 시험 상태: {"connected":true,"tanks":[{"id","name","x","y"}],"diameter":{"min","default","max"},
 *  "active":{"tank_id","leaking","x","y","diameter_m"}|null} (길이 단위 m) */
export function toLeakScenario(msg) {
  const d = parseJsonString(msg);
  if (!d || !Array.isArray(d.tanks) || !d.diameter) return null;
  const a = d.active;
  return {
    connected: !!d.connected,
    tanks: d.tanks.map((t) => ({ id: String(t.id), name: String(t.name ?? t.id) })),
    diameter: d.diameter,
    active: a ? { tankId: String(a.tank_id ?? '-'), leaking: !!a.leaking, diameterM: Number.isFinite(a.diameter_m) ? a.diameter_m : null } : null,
  };
}

/** 이력 서비스 응답 → 행 배열. 예시 형식: { records: [{time, zone, type, result}] } */
export function toHistoryRows(res) {
  const rows = res && Array.isArray(res.records) ? res.records : [];
  return rows.map((r) => ({
    time: String(r.time ?? '-'),
    zone: String(r.zone ?? '-'),
    type: String(r.type ?? '-'),
    result: String(r.result ?? '-'),
  }));
}

// ── 5-3 실측 경로: /facility/tank_state · /facility/station_state ─────────────
// 기존 /tank_status 모의 경로(std_msgs/String)와 섞지 않는다. NaN·오래된 관측·
// 모름 코드는 정상값으로 보여주지 않고 '미확인'으로 판정한다.

/** 8기 IBC ID (facility_slots.yaml와 같은 순서). A·B는 저장 칸이 아니라 작업장이다. */
export const TANK_IDS = ['N_1', 'N_2', 'N_3', 'N_4', 'S_1', 'S_2', 'S_3', 'S_4'];
export const STATION_IDS = ['A', 'B'];
export const UNKNOWN_LABEL = '미확인';

/** TankState.phase 코드 → 화면 글자. 모름(0)은 미확인이다. */
export const TANK_PHASE_LABELS = {
  0: UNKNOWN_LABEL, 1: '빈 통', 2: '운반 중', 3: '작업장 배치',
  4: '주입 완료', 5: '배관 해제', 6: '복귀 완료',
};
/** StationState.supply_flow 코드 → 화면 글자. */
export const FLOW_LABELS = { 0: UNKNOWN_LABEL, 1: '정지', 2: '공급 중' };
/** StationState.pipe_state 코드 → 화면 글자. */
export const PIPE_LABELS = { 0: UNKNOWN_LABEL, 1: '분리', 2: '연결' };

function headerStampMs(msg) {
  return rosTimeMs(msg?.header?.stamp);
}

export function rosTimeMs(stamp) {
  if (!stamp || !Number.isInteger(stamp.sec) || stamp.sec < 0
      || !Number.isInteger(stamp.nanosec) || stamp.nanosec < 0 || stamp.nanosec >= 1e9) return null;
  return stamp.sec * 1000 + Math.floor((stamp.nanosec ?? 0) / 1e6);
}

/** /facility/tank_state (TankState) → IBC 실측 한 건. NaN은 null(미확인)이다. */
export function toTankState(msg) {
  if (!msg || typeof msg.tank_id !== 'string' || !msg.tank_id) return null;
  return {
    tankId: msg.tank_id,
    location: String(msg.location ?? ''),
    phase: Number.isFinite(msg.phase) ? msg.phase : 0,
    volumeL: Number.isFinite(msg.volume_l) ? msg.volume_l : null,
    massKg: Number.isFinite(msg.mass_kg) ? msg.mass_kg : null,
    stampMs: headerStampMs(msg),
  };
}

/** /facility/station_state (StationState) → 작업장 실측 한 건. */
export function toStationState(msg) {
  if (!msg || typeof msg.station_id !== 'string' || !msg.station_id) return null;
  return {
    stationId: msg.station_id,
    flow: Number.isFinite(msg.supply_flow) ? msg.supply_flow : 0,
    pipe: Number.isFinite(msg.pipe_state) ? msg.pipe_state : 0,
    tankId: String(msg.tank_id ?? ''),
    volumeL: Number.isFinite(msg.volume_l) ? msg.volume_l : null,
    stampMs: headerStampMs(msg),
  };
}

/** 실측값 하나의 미확인 판정. NaN(모름)·오래된 관측은 정상값으로 보여주지 않는다. */
export function measuredValue(value, stampMs, nowMs, staleMs) {
  if (!Number.isFinite(value) || value < 0) {
    return { value: null, unknown: true, reason: '관측값 없음' };
  }
  if (!Number.isFinite(stampMs) || !Number.isFinite(nowMs)
      || nowMs - stampMs < 0 || nowMs - stampMs > staleMs) {
    return { value: null, unknown: true, reason: '관측 지연' };
  }
  return { value, unknown: false, reason: '' };
}

/** 8기 IBC + A/B 작업장 스냅숏. 관측이 없는 항목도 미확인 행으로 채운다(매핑 고정). */
export function facilitySnapshot(tanksById, stationsById, nowMs, staleMs, receivedNowMs = null) {
  const fresh = (row) => !measuredValue(0, row.stampMs, nowMs, staleMs).unknown
    && (receivedNowMs === null || (Number.isFinite(row.receivedMs)
      && receivedNowMs - row.receivedMs <= staleMs));
  const tankRows = TANK_IDS.map((id) => {
    const t = tanksById[id];
    if (!t) {
      return { id, location: '-', phaseLabel: UNKNOWN_LABEL, volumeText: UNKNOWN_LABEL, unknown: true, reason: '관측 없음' };
    }
    const stale = !fresh(t);
    const measured = measuredValue(t.volumeL, stale ? null : t.stampMs, nowMs, staleMs);
    return {
      id,
      location: stale ? UNKNOWN_LABEL : t.location || '-',
      phaseLabel: stale ? UNKNOWN_LABEL : TANK_PHASE_LABELS[t.phase] ?? UNKNOWN_LABEL,
      volumeL: measured.value,
      volumeText: measured.unknown ? UNKNOWN_LABEL : `${measured.value.toFixed(1)} L`,
      unknown: measured.unknown || stale,
      reason: stale ? '관측 지연' : measured.reason,
    };
  });
  const stationRows = STATION_IDS.map((id) => {
    const s = stationsById[id];
    if (!s) {
      return { id, flowLabel: UNKNOWN_LABEL, pipeLabel: UNKNOWN_LABEL, tankId: '-', volumeText: UNKNOWN_LABEL, unknown: true, reason: '관측 없음' };
    }
    const stale = !fresh(s);
    const tank = tanksById[s.tankId];
    const matched = !stale && s.pipe === 2 && tank && fresh(tank) && tank.location === id;
    const measured = measuredValue(matched ? s.volumeL : null, s.stampMs, nowMs, staleMs);
    return {
      id,
      flowLabel: stale ? UNKNOWN_LABEL : FLOW_LABELS[s.flow] ?? UNKNOWN_LABEL,
      pipeLabel: stale ? UNKNOWN_LABEL : PIPE_LABELS[s.pipe] ?? UNKNOWN_LABEL,
      tankId: matched ? s.tankId : '-',
      volumeText: measured.unknown ? UNKNOWN_LABEL : `${measured.value.toFixed(1)} L`,
      unknown: stale || measured.unknown,
      reason: stale ? '관측 지연' : measured.reason,
    };
  });
  return { tanks: tankRows, stations: stationRows };
}

/** 실측 스냅숏 → 기존 지도 칸 표시 형식({id, state, fill, valve, zone}). */
export function toMapTanks(snapshot, targetL = 900) {
  return snapshot.tanks.map((row) => ({
    id: row.id,
    state: row.phaseLabel,
    fill: row.unknown || row.volumeL === null
      ? null
      : Math.max(0, Math.min(100, Math.round((row.volumeL / targetL) * 100))),
    valve: 'UNKNOWN',
    zone: TANK_IDS.includes(row.location) ? row.location.replace('_', '') : row.location,
  }));
}
