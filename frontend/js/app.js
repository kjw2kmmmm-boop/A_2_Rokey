// 진입점: 연결 → 화면 구성 → 토픽 구독 연결.
import { CONFIG } from './config.js';
import { RosClient } from './ros.js';
import { MockRosClient, createMockControls } from './mock.js';
import * as A from './adapters.js';
import { createSiteView } from './views/site.js';
import { createControlView } from './views/control.js';
import { createLeakTestView } from './views/leaktest.js';
import { createHistoryView } from './views/history.js';
import { createLeakAlert } from './views/leak.js';
import { createCameraView } from './views/camview.js';
import { formatClock } from './common/format.js';

const TOAST_MS = 4000;

const mock = new URLSearchParams(location.search).has('mock');
const client = mock ? new MockRosClient(CONFIG) : new RosClient(CONFIG.rosbridgeUrl, CONFIG.reconnectMs);
const $ = (id) => document.getElementById(id);

// 화면 전환 (주소 #site, #cameras ... 로 바로 열 수 있다)
const tabs = document.querySelectorAll('.sidebar nav button');
function showTab(id) {
  const tab = [...tabs].find((b) => b.dataset.tab === id) ?? tabs[0];
  tabs.forEach((b) => b.classList.toggle('active', b === tab));
  document.querySelectorAll('main > .page').forEach((s) => s.classList.toggle('hidden', s.id !== tab.dataset.tab));
  $('page-title').textContent = tab.textContent.trim();
  history.replaceState(null, '', `${location.search}#${tab.dataset.tab}`);
}
tabs.forEach((b) => b.addEventListener('click', () => showTab(b.dataset.tab)));

// 알림 토스트
let toastTimer = null;
function toast(text, ok) {
  const t = $('toast');
  t.textContent = text;
  t.className = `toast ${ok ? 'toast-ok' : 'toast-bad'}`;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.add('hidden'), TOAST_MS);
}

// 화면 구성
const cameras = createCameraView($('cameras'), CONFIG, { mock, isActive: () => !$('cameras').classList.contains('hidden') });
const site = createSiteView($('site'), CONFIG, {
  mock,
  onOpenCamera: (camId) => {
    cameras.select(camId);
    showTab('cameras');
  },
});
const control = createControlView($('control'), CONFIG, client, { onResult: (r) => toast(r.text, r.ok) });
const leakTest = createLeakTestView(control.extra, CONFIG, { run: control.run });
createHistoryView($('history'), CONFIG, client);
const leak = createLeakAlert($('leak-alert'), CONFIG, {
  mock,
  cameraForZone: (zone) => site.cameraForZone(zone),
  onLeakChange: (l) => {
    site.setLeak(l);
    cameras.setLeak(l);
  },
});

// 상단 비상정지: 확인 없이 바로 요청
const estop = $('estop');
estop.addEventListener('click', async () => {
  estop.disabled = true;
  await control.emergencyStop();
  estop.disabled = !client.connected;
});

// 연결 상태: 끊기면 배너 표시 + 명령 버튼 비활성화
function setConnected(connected, text) {
  const conn = $('conn-status');
  conn.textContent = connected ? '연결됨' : '연결 끊김';
  conn.className = `conn ${connected ? 'conn-ok' : 'conn-bad'}`;
  $('conn-detail').textContent = text;
  $('conn-banner').textContent = `${text} — 명령 버튼이 잠겨 있습니다`;
  $('conn-banner').classList.toggle('hidden', connected);
  control.setEnabled(connected);
  leakTest.setEnabled(connected);
  estop.disabled = !connected;
}
$('mock-badge').classList.toggle('hidden', !mock);
if (mock) $('mock-badge').after(createMockControls(client)); // 미리보기 전용 '신호 끊기' 버튼
setConnected(false, `${CONFIG.rosbridgeUrl} 연결 중`);
client.addEventListener('status', (e) => setConnected(e.detail.connected, e.detail.text));

// 시계
const clock = () => ($('clock').textContent = formatClock());
setInterval(clock, 1000);
clock();

// 토픽 구독: 메시지는 adapters 를 거쳐 화면으로
const on = (topic, adapt, apply) =>
  client.subscribe(topic.name, topic.type, (msg) => {
    const data = adapt(msg);
    if (data !== null) apply(data);
  });
for (const r of CONFIG.robots) {
  on(r.poseTopic, A.toRobotPose, (p) => {
    site.setPose(r.id, p);
    cameras.setPose(r.id, p);
  });
  on(r.stateTopic, A.toRobotState, (s) => {
    site.setRobotState(r.id, s);
    cameras.setRobotState(r.id, s);
  });
}
// 5-3 실측 경로: /facility/tank_state(8기)·station_state(A·B)만 본다.
// 기존 /tank_status 모의 경로(std_msgs/String)와 실측값을 섞지 않는다.
let latestTanks = {};
let latestStations = {};
let simClock = null;
const emitFacility = () => {
  const wallNow = Date.now();
  const receiptNow = performance.now();
  const snapshot = A.facilitySnapshot(
    latestTanks, latestStations, simClock ?? wallNow, CONFIG.staleSec * 1000, receiptNow);
  site.setFacility(snapshot);
  site.setTanks(A.toMapTanks(snapshot));
  cameras.setTanks(A.toMapTanks(snapshot));
};
function acceptFacilityRow(rows, id, observation) {
  if (observation.stampMs === null
      || (rows[id] && observation.stampMs <= rows[id].stampMs)) return;
  rows[id] = { ...observation, receivedMs: performance.now() };
  emitFacility();
}
if (!mock) {
  on({ name: '/clock', type: 'rosgraph_msgs/msg/Clock' }, (msg) => A.rosTimeMs(msg.clock), (stamp) => {
    if (simClock !== null && stamp < simClock) {
      latestTanks = {};
      latestStations = {};
    }
    simClock = stamp;
  });
}
on(CONFIG.topics.tankState, A.toTankState, (t) => {
  if (A.TANK_IDS.includes(t.tankId)) acceptFacilityRow(latestTanks, t.tankId, t);
});
on(CONFIG.topics.stationState, A.toStationState, (s) => {
  if (A.STATION_IDS.includes(s.stationId)) acceptFacilityRow(latestStations, s.stationId, s);
});
setInterval(emitFacility, 1000);
on(CONFIG.topics.leakEvent, A.toLeakEvent, (l) => leak.update(l));
let safetyMode = 0;
on(CONFIG.topics.safetyStatus, A.toSafetyStatus, (s) => {
  leakTest.setSafety(s);
  if (safetyMode !== 0 && s.mode === 0) leak.clear(); // 대응 실패로 남은 누출 표시는 정상으로 돌아오면 지운다
  safetyMode = s.mode;
});
on(CONFIG.topics.leakScenario, A.toLeakScenario, (s) => leakTest.setScenario(s));

showTab(location.hash.slice(1) || 'site');
client.connect();
