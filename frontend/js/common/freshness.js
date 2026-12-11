// 데이터 신선도(신호 끊김) 판정과 '실시간 / 신호 끊김 / 데이터 없음' 배지. 현장·카메라 화면이 같이 쓴다.

/** 신호 끊김을 다시 확인하는 주기 (ms) */
export const STALE_CHECK_MS = 500;

/**
 * 마지막 수신 시각이 오래됐는지.
 * @param {number} lastMs 마지막으로 받은 시각 (Date.now() 값, 한 번도 안 받았으면 0)
 * @param {number} nowMs 지금 시각 (Date.now() 값)
 * @param {number} staleSec 이 시간(초) 넘게 새 데이터가 없으면 끊김으로 본다 (config.staleSec)
 * @returns {boolean} 한 번도 안 받았거나 staleSec 를 넘겼으면 true
 */
export function isStale(lastMs, nowMs, staleSec) {
  return lastMs === 0 || nowMs - lastMs > staleSec * 1000;
}

/**
 * 상태 배지 갱신.
 * @param {HTMLElement} badge 배지 요소
 * @param {{hasData: boolean, stale: boolean}} state hasData=한 번이라도 받았는지, stale=끊겼는지
 */
export function renderLiveBadge(badge, { hasData, stale }) {
  badge.className = stale ? 'badge badge-stale' : 'badge badge-live';
  badge.textContent = !hasData ? '데이터 없음' : stale ? '신호 끊김' : '실시간';
}
