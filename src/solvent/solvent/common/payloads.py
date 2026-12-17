"""
프론트엔드·DB 와 주고받는 JSON 메시지(std_msgs/String) 형식.

frontend/js/adapters.js 가 읽는 형식과 같아야 한다. 필드를 바꾸면 그 파일도 같이 바꾼다 (⚠ 팀 확정 전 임시 형식).
노드는 dict 를 직접 짜지 말고 이 함수로 만든 뒤 ros_msgs.to_json_string 으로 보낸다.
"""
from typing import Iterable, Optional

# 누출 대응 단계 (adapters.js LEAK_STAGES 와 같은 순서)
LEAK_STAGE_DETECTED = 'detected'
LEAK_STAGE_VALVE_CLOSED = 'valve_closed'
LEAK_STAGE_APPROACHING = 'approaching'    # 로봇이 누출 앞으로 이동
LEAK_STAGE_CHECKING = 'checking'          # 손목 카메라로 누출 확인·거리 측정
LEAK_STAGE_ADJUSTING = 'adjusting'        # 청소 거리로 다시 이동
LEAK_STAGE_CLEANING = 'cleaning'
LEAK_STAGE_RECHECKING = 'rechecking'
LEAK_STAGE_RETURNING = 'returning'
LEAK_STAGE_DONE = 'done'
LEAK_STAGE_REWORK = 'rework'      # 재확인에서 남아 있으면 다시 청소
LEAK_STAGE_FAILED = 'failed'      # 로봇이 대응을 끝내지 못함 (운영자 확인 필요)
LEAK_STAGES = (LEAK_STAGE_DETECTED, LEAK_STAGE_VALVE_CLOSED, LEAK_STAGE_APPROACHING,
               LEAK_STAGE_CHECKING, LEAK_STAGE_ADJUSTING, LEAK_STAGE_CLEANING,
               LEAK_STAGE_RECHECKING, LEAK_STAGE_RETURNING, LEAK_STAGE_DONE, LEAK_STAGE_REWORK, LEAK_STAGE_FAILED)

# 탱크 상태 (adapters.js TANK_STATE_LABELS 의 키)
TANK_EMPTY = 'EMPTY'
TANK_WAITING = 'WAITING'
TANK_INJECTING = 'INJECTING'
TANK_FULL = 'FULL'
TANK_CARRYING = 'CARRYING'
TANK_STORED = 'STORED'
TANK_DONE = 'DONE'
TANK_STATES = (TANK_EMPTY, TANK_WAITING, TANK_INJECTING, TANK_FULL, TANK_CARRYING, TANK_STORED,
               TANK_DONE)

VALVE_OPEN = 'OPEN'
VALVE_CLOSED = 'CLOSED'


def leak_event(event_id, zone: str, stage: str, source: str,
               x_m: Optional[float] = None, y_m: Optional[float] = None, **extra) -> dict:
    """
    누출 알림 (/leak_event). 같은 누출은 event_id 를 유지하고 stage 만 바꿔 다시 보낸다.

    source: 'cv'(카메라), 'sensor' 등. x_m, y_m: map 기준 바닥 위치 (모르면 None)
    extra: camera_id, bbox 처럼 추가로 싣고 싶은 값 (화면은 모르는 키를 무시한다)
    """
    if stage not in LEAK_STAGES:
        raise ValueError(f'알 수 없는 누출 단계: {stage} (가능: {LEAK_STAGES})')
    return {'event_id': event_id, 'zone': str(zone), 'stage': stage, 'source': source,
            'x': x_m, 'y': y_m, **extra}


def robot_state(state: str, task: str, battery_pct: Optional[float] = None, **extra) -> dict:
    """
    로봇 상태 (/<robot>/robot_state).

    state: 상태 머신 상태 이름, task: 사람이 읽을 작업 설명
    """
    return {'state': state, 'task': task, 'battery': battery_pct, **extra}


def tank(tank_id: str, state: str, zone: str, fill_pct: Optional[float] = None,
         valve: str = VALVE_CLOSED) -> dict:
    """탱크 하나 (tank_status 의 tanks 항목). 모르는 상태 코드는 ValueError."""
    if state not in TANK_STATES:
        raise ValueError(f'알 수 없는 탱크 상태: {state} (가능: {TANK_STATES})')
    if valve not in (VALVE_OPEN, VALVE_CLOSED):
        raise ValueError(f'밸브 상태는 {VALVE_OPEN} 또는 {VALVE_CLOSED}: {valve}')
    return {'id': str(tank_id), 'state': state, 'fill': fill_pct, 'valve': valve,
            'zone': str(zone)}


def tank_status(tanks: Iterable[dict]) -> dict:
    """탱크 목록 (/tank_status). tanks 는 tank() 로 만든 dict 들."""
    return {'tanks': list(tanks)}
