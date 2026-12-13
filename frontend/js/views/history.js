// 이력 조회: 필터(기간 · 저장 칸 · 이벤트) → db_node 서비스 호출 → 표.
import { el } from '../common/dom.js';
import { toHistoryRows } from '../adapters.js';
import { FACILITY_LAYOUT } from '../facility_layout.js';

const EVENT_TYPES = ['누출', '주입', '청소', '적재'];

function select(allLabel, values) {
  const s = el('select', null, el('option', null, allLabel), ...values.map((v) => el('option', null, v)));
  s.firstChild.value = '';
  return s;
}

function field(label, input) {
  return el('label', 'field', el('span', null, label), input);
}

export function createHistoryView(root, config, client) {
  const from = el('input');
  from.type = 'date';
  const to = el('input');
  to.type = 'date';
  const zone = select('전체', FACILITY_LAYOUT.bays.map((b) => b.id));
  const type = select('전체', EVENT_TYPES);
  const search = el('button', 'btn btn-primary', '조회');
  search.type = 'button';
  const status = el('span', 'muted');
  const tbody = el('tbody');
  const table = el('table', 'table',
    el('thead', null, el('tr', null, ...['시간', '저장 칸', '이벤트', '결과'].map((h) => el('th', null, h)))),
    tbody);

  search.addEventListener('click', async () => {
    const S = config.services.history;
    const req = { from_time: from.value, to: to.value, zone: zone.value, type: type.value };
    search.disabled = true;
    status.textContent = '조회 중...';
    try {
      const response = await client.callService(S.name, S.type, req, config.serviceTimeoutMs);
      if (response.success === false) throw new Error(response.message || '이력 조회에 실패했습니다.');
      const rows = toHistoryRows(response);
      render(rows);
      status.textContent = `${rows.length}건`;
    } catch (e) {
      render([]);
      status.textContent = `조회 실패: ${e.message}`;
    } finally {
      search.disabled = false;
    }
  });

  function render(rows) {
    if (!rows.length) {
      tbody.replaceChildren(el('tr', null, Object.assign(el('td', 'empty', '조회 결과 없음'), { colSpan: 4 })));
      return;
    }
    tbody.replaceChildren(...rows.map((r) => el('tr', null,
      el('td', 'mono', r.time), el('td', null, r.zone),
      el('td', null, el('span', `tag tag-${EVENT_TYPES.indexOf(r.type)}`, r.type)),
      el('td', null, r.result))));
  }

  root.append(
    el('section', 'panel',
      el('div', 'filters', field('시작일', from), field('종료일', to), field('저장 칸', zone), field('이벤트', type), search, status),
      el('div', 'table-wrap', table)),
  );
  render([]);
}
