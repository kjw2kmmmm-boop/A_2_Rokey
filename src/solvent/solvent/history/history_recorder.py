"""TM 기록 이벤트(/task_manager/history_event)를 기존 스키마 쓰기 명령으로 바꾼다.

5-3 합의 계약(std_msgs/String JSON, 총괄 기본안): 종류는 task_started,
task_finished, leak_detected, leak_stage, leak_finished이고 필드는 run_id,
task_id, incident_id, task_type, zone, event_utc, stage, result, failure_code다.

- 시작/종료는 (run_id, task_id)로 묶고, 사건은 (run_id, incident_id)로 묶는다.
  식별자는 TM이 정한 값을 그대로 쓴다(재합성하지 않는다).
- DB 시각은 이벤트의 event_utc(UTC ISO-8601)를 우선하고, 없으면 노드가 이벤트를
  받은 저장 시각(stamp)을 쓴다. 시작과 종료에 event_utc가 있으면 같은 시계의
  실제 이벤트 시각이고, 저장 시각은 수신 시각이다.
- leak_stage는 외래키(FK) 때문에 leak_finished 이전에는 내보내지 않고 버퍼에
  두었다가 leak_finished 명령 뒤에 같은 플러시에서 저장한다.
- 상태 스냅샷 추론은 쓰지 않는다. 개별 작업 키·청소·복구 승인은 명시 이벤트만
  반영하며, 같은 식별자의 반복 종료는 레코더에서 걸러지고 그래도 온 재전송은
  HistoryStore의 기본키·중복 판정이 거른다.

명령 적용과 실패 로깅은 노드(#history_write_node)와 history_apply가 한다.
"""

from typing import Dict, List, Optional, Tuple

# 명령 종류: HistoryStore 메서드와 1:1 대응한다.
TASK = 'task'
LEAK = 'leak'
STAGE = 'stage'
INTERRUPTION = 'interruption'
RESUME = 'resume'

# 합의된 이벤트 종류 (/task_manager/history_event JSON의 kind 값).
TASK_STARTED = 'task_started'
TASK_FINISHED = 'task_finished'
LEAK_DETECTED = 'leak_detected'
LEAK_STAGE = 'leak_stage'
LEAK_FINISHED = 'leak_finished'
RECOVERY_APPROVED = 'recovery_approved'
EVENT_KINDS = (TASK_STARTED, TASK_FINISHED, LEAK_DETECTED, LEAK_STAGE,
               LEAK_FINISHED, RECOVERY_APPROVED)

# tasks.task_type은 TM이 절차(DELIVER/RETURN→tank_transport, FILL→waste_fill)로
# 매핑해 보내는 값을 그대로 쓴다. 여기서 판정하지 않는다.

RECOVERY_STAGE = '복구 승인'
DETECTED_STAGE = '유출 감지'

# 합의된 기록 이벤트 토픽. TM 발행부와 이 노드가 같은 이름을 쓴다(총괄 등록 대상).
HISTORY_EVENT_TOPIC = '/task_manager/history_event'


class WriteQueue:
    """상한이 있는 쓰기 명령 대기줄. 넘치면 가장 오래된 명령을 버리고 센다."""

    def __init__(self, max_size: int = 200) -> None:
        if max_size < 1:
            raise ValueError('대기줄 상한은 1 이상이어야 합니다.')
        self.max_size = max_size
        self.items: List[Tuple[str, dict]] = []
        self.dropped = 0

    def push(self, name: str, values: dict) -> bool:
        """명령을 넣는다. 가득 차면 가장 오래된 것을 버리고 거짓을 반환한다."""
        dropped = False
        if len(self.items) >= self.max_size:
            self.items.pop(0)
            self.dropped += 1
            dropped = True
        self.items.append((name, values))
        return not dropped

    def take(self) -> List[Tuple[str, dict]]:
        """쌓인 명령을 모두 꺼낸다."""
        taken, self.items = self.items, []
        return taken


def _text(value: object) -> str:
    return str(value) if value is not None else ''


class HistoryRecorder:
    """명시 기록 이벤트를 이력 쓰기 명령으로 바꾼다. 콜백은 즉시 반환한다."""

    def __init__(self, queue: Optional[WriteQueue] = None) -> None:
        self.queue = queue if queue is not None else WriteQueue()
        # 시작/종료 누적: (run_id, task_id) → started_at(UTC).
        self._runs: Dict[Tuple[str, str], str] = {}
        self._finished_runs: set[Tuple[str, str]] = set()
        # 사건 누적: (run_id, incident_id) → {zone, detected_at, stages: [...]}.
        self._incidents: Dict[Tuple[str, str], dict] = {}
        self._finished_incidents: set[Tuple[str, str]] = set()

    # ---- 이벤트 입력 ----------------------------------------------------------
    def on_event(self, event: Dict[str, object], stamp: str) -> None:
        """기록 이벤트 한 건(JSON 디코딩 결과)을 반영한다. 입출력 없이 즉시 반환."""
        kind = _text(event.get('kind'))
        if kind not in EVENT_KINDS:
            return
        run_id = _text(event.get('run_id'))
        if not run_id:
            return
        event_utc = _text(event.get('event_utc')) or stamp
        if kind == TASK_STARTED:
            key = (run_id, _text(event.get('task_id')))
            if not key[1] or key in self._finished_runs:
                return
            self._runs.setdefault(key, event_utc)
        elif kind == TASK_FINISHED:
            self._finish_task(run_id, _text(event.get('task_id')), event, event_utc)
        elif kind == LEAK_DETECTED:
            self._open_incident(run_id, _text(event.get('incident_id')),
                                event, event_utc)
        elif kind == LEAK_STAGE:
            self._add_stage(run_id, _text(event.get('incident_id')), event,
                            event_utc)
        elif kind == RECOVERY_APPROVED:
            self._add_stage(run_id, _text(event.get('incident_id')),
                            {'stage': RECOVERY_STAGE}, event_utc)
        elif kind == LEAK_FINISHED:
            self._finish_incident(run_id, _text(event.get('incident_id')),
                                  event, event_utc)

    # ---- 작업 시작/종료 --------------------------------------------------------
    def _finish_task(self, run_id: str, task_id: str, event: Dict[str, object],
                     event_utc: str) -> None:
        key = (run_id, task_id)
        result = _text(event.get('result'))
        if not task_id or key in self._finished_runs or result not in ('success', 'failed'):
            return
        started_at = self._runs.pop(key, event_utc)
        self._finished_runs.add(key)
        values = {
            # DB 기본키는 다른 실행의 같은 번호와 충돌하지 않게 복합 문자열이다.
            'task_id': f'{run_id}/{task_id}',
            'task_type': _text(event.get('task_type')),
            'started_at': started_at,
            'ended_at': event_utc,
            'result': result,
        }
        failure_code = _text(event.get('failure_code'))
        if failure_code:
            values['failure_code'] = failure_code
        self.queue.push(TASK, values)

    # ---- 사건 감지/단계/종료 ---------------------------------------------------
    def _open_incident(self, run_id: str, incident_id: str,
                       event: Dict[str, object], event_utc: str) -> None:
        key = (run_id, incident_id)
        if not incident_id or key in self._finished_incidents:
            return
        record = self._incidents.setdefault(key, {
            'zone': _text(event.get('zone')),
            'detected_at': event_utc,
            'stages': [],
        })
        record.setdefault('detected_at', event_utc)
        record['zone'] = record['zone'] or _text(event.get('zone'))
        self._push_stage_buffered(key, DETECTED_STAGE, event_utc)

    def _add_stage(self, run_id: str, incident_id: str,
                   event: Dict[str, object], event_utc: str) -> None:
        key = (run_id, incident_id)
        record = self._incidents.get(key)
        if record is None or key in self._finished_incidents:
            return
        stage = _text(event.get('stage'))
        if stage:
            self._push_stage_buffered(key, stage, event_utc)

    def _push_stage_buffered(self, key: Tuple[str, str], stage: str,
                             occurred_at: str) -> None:
        """FK 제약 때문에 leak_finished 전까지 단계 기록은 버퍼에만 둔다.

        같은 단계와 시각의 중복 버퍼는 제거한다.
        """
        record = self._incidents[key]
        entry = {'leak_id': key[1], 'stage': stage, 'occurred_at': occurred_at}
        if entry in record['stages']:
            return
        record['stages'].append(entry)

    def _finish_incident(self, run_id: str, incident_id: str,
                         event: Dict[str, object], event_utc: str) -> None:
        key = (run_id, incident_id)
        result = _text(event.get('result'))
        if not incident_id or key in self._finished_incidents or result not in ('success', 'failed'):
            return
        record = self._incidents.pop(key, {})
        self._finished_incidents.add(key)
        values = {
            'leak_id': incident_id,
            'zone': record.get('zone') or _text(event.get('zone')) or incident_id,
            'detected_at': record.get('detected_at') or event_utc,
            'completed_at': event_utc,
            'result': result,
        }
        failure_code = _text(event.get('failure_code'))
        if failure_code:
            values['failure_code'] = failure_code
        # leak 행을 먼저, 버퍼에 둔 단계 기록을 같은 플러시에 뒤이어.
        self.queue.push(LEAK, values)
        for stage in record.get('stages', []):
            self.queue.push(STAGE, stage)
