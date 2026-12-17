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
  { id: 'returning', label: '복귀 중' },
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
    fixedPuddleLengthM: Number.isFinite(d.fixed_puddle_length_m) ? d.fixed_puddle_length_m : null,
    active: a ? {
      tankId: String(a.tank_id ?? '-'),
      leaking: !!a.leaking,
      waitingForValve: !!a.waiting_for_valve,
      targetReached: !!a.target_reached,
      stopReason: String(a.stop_reason ?? ''),
      diameterM: Number.isFinite(a.diameter_m) ? a.diameter_m : null,
    } : null,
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
