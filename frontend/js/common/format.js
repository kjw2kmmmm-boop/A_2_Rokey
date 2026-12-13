// 화면에 보여 줄 값 포맷. 같은 값을 화면마다 다르게 쓰지 않게 모았다.

/**
 * 시:분:초 (브라우저 지역 형식). 시계·로그 시각에 쓴다.
 * @param {Date} [date] 없으면 지금
 */
export function formatClock(date = new Date()) {
  return date.toLocaleTimeString();
}
