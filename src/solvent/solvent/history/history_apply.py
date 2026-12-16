"""기록 노드가 쓰기 명령을 기존 HistoryStore로 적용한다 (ROS 비의존).

history_recorder가 만든 (종류, 값) 명령을 기존 스키마의 HistoryStore 메서드로
옮긴다. 기대하는 입력이 아니면 저장하지 않고 사유를 반환해, 노드가 로그로
남길 수 있게 한다. DB 시각은 이미 UTC ISO-8601 문자열로 들어온다(11번).
"""

from typing import Tuple

from solvent.history.history_store import HistoryStore


def apply_command(store: HistoryStore, name: str,
                  values: dict) -> Tuple[bool, str]:
    """쓰기 명령 한 건을 적용한다. (성공, 사유)를 반환하고 예외를 밖으로 안 던진다."""
    try:
        if name == 'task':
            result = store.record_task(
                values['task_id'], values['task_type'], values['started_at'],
                values['ended_at'], values['result'],
                values.get('failure_code'))
        elif name == 'leak':
            result = store.record_leak_event(
                values['leak_id'], values['zone'], values['detected_at'],
                values['completed_at'], values['result'],
                values.get('failure_code'))
        elif name == 'stage':
            result = store.record_leak_stage(
                values['leak_id'], values['stage'], values['occurred_at'])
        elif name == 'interruption':
            result = store.record_task_interruption(
                values['task_id'], values['leak_id'])
        elif name == 'resume':
            result = store.record_task_resume(
                values['task_id'], values['leak_id'], values['resumed_at'])
        else:
            return False, f'알 수 없는 쓰기 명령: {name}'
    except (KeyError, ValueError) as error:
        return False, f'쓰기 명령 값 오류({name}): {error}'
    return result.success, result.message
