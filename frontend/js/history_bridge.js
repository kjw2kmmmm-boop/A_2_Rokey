// DB → 기존 이력 화면 사이의 임시 연결 코드 (PKG-08).
// db_node 의 실제 ROS 서비스 타입/이름은 아직 정해지지 않아서 이 파일은
// ROS 인터페이스를 만들지 않는다. DB 계층이 넘긴 {time, zone, category,
// result} 행을 기존 adapters.js 의 응답 형식 {records:[...]} 으로 바꾼다.
// 카테고리 이름은 db.md 8번(누출/작업/밸브/에러)을 따른다.
import { toHistoryRows } from './adapters.js';

export const HISTORY_CATEGORY_LABELS = Object.freeze({
  leak: '누출',
  task: '작업',
  valve: '밸브',
  fault: '에러',
});

/** DB 카테고리 코드를 화면 글자로 바꾼다. 모르는 값은 그대로 보여준다. */
export function categoryLabel(category) {
  return HISTORY_CATEGORY_LABELS[category] ?? String(category ?? '-');
}

/** DB 행 배열 → 기존 adapters.toHistoryRows 가 읽는 서비스 응답 형식 */
export function toHistoryServiceResponse(rows) {
  const records = Array.isArray(rows) ? rows : [];
  return {
    records: records.map((row) => ({
      time: String(row.time ?? '-'),
      zone: row.zone === null || row.zone === undefined || row.zone === '' ? '-' : String(row.zone),
      type: categoryLabel(row.category),
      result: String(row.result ?? '-'),
    })),
  };
}

/** DB 행 배열 → 기존 이력 표가 바로 쓰는 행 배열 */
export function toHistoryRowsFromRecords(rows) {
  return toHistoryRows(toHistoryServiceResponse(rows));
}
