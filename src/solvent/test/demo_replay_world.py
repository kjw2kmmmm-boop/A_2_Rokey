"""
시연 순서 재생 시험 세계 (시험 전용, ROS·Isaac 없음). DemoSequence 를 가짜 지게차·시설·마스터·매니저와 돌린다.

시간 출처 (모든 관측에 source 로 남긴다)
  log:   지게차 N_1 → A 하역·인출, N_2 접근·정렬 소요와 차축 위치. data/demo_replay/*_steps.json
         (108 Isaac 2026-12-17 full-cycle 로그에서 단계 완료 시각만 뽑음, 출처·sha256 는 그 파일에)
  code:  배관 3 s, 900 L 20 s 주입 (isaac_sim/scripts/fake_fill_facility.py 상수)
  synthetic: 그 밖의 모든 것 (B 쪽 지게차 동작은 A 쪽 시간 재사용, 마스터 밸브·홈 시간, 누출·CCTV·누출 대응·승인,
         매니저 격리 흉내). 물리 결과가 아니다

실행: python3 src/solvent/test/demo_replay_world.py --scenario main --out <폴더>
"""
import argparse
from dataclasses import dataclass, field
import json
from pathlib import Path
import sys
from typing import Optional

TEST_DIR = Path(__file__).resolve().parent
PKG_DIR = TEST_DIR.parent
sys.path.insert(0, str(PKG_DIR))

from solvent.task_manager.demo_sequence import (  # noqa: E402
    CmdKind, Command, config_from_params, DemoSequence, Mode, xy_param,
)

import yaml  # noqa: E402

LOG_STEPS_FILE = TEST_DIR / 'data' / 'demo_replay' / 'forklift_full_cycle_m8aksrqk_steps.json'
CONFIG_FILE = PKG_DIR / 'config' / 'demo_sequence.yaml'
DT_SEC = 0.1
STATION_PERIOD_SEC = 0.5
ROBOT_PERIOD_SEC = 0.2
SAFETY_PERIOD_SEC = 0.5
END_SEC = 1500.0
PIPE_MOTION_SEC = 3.0                 # code: fake_fill_facility.PIPE_MOTION_SEC
FILL_SEC_PER_TANK = 20.0              # code: fake_fill_facility.FILL_SEC_PER_TANK
FULL_L = 900.0                        # code: fake_fill_facility.FULL_L
AISLE_MIRROR_Y_M = 7.0
# synthetic: B 쪽 지게차 위치 = A 쪽 위치를 통로 가운데(y 3.5)로 뒤집음 (A y=6, B y=1)
SETTLE_SEC = 0.3                      # synthetic: 단계 끝 → 정지 관측
# synthetic 시간 (s)
SYN = {
    'first_drive_start': 0.0, 'drive_lift_initial': 40.0, 'valve_open': 55.0, 'valve_close': 55.0,
    'master_home': 25.0, 'flow_change': 0.5, 'leak_after_close_a_sent': 8.0, 'cctv_detect': 2.0,
    'tm_isolate': 1.0, 'inspect_source': 6.0, 'await_tool': 4.0, 'nav2_approach': 20.7,
    # 위 두 값은 log: 108 leak_clean/launch_1217_214920.log (접근 2.3→23.0 s, 손목 CV 23.0→27.8 s)
    'wrist_cv': 4.8,
    'clean': 40.0, 'reinspect': 5.0, 'operator_approval': 10.0,
}
# 사용자 확정 2026-12-18: S_3 기준 통로 방향 1.2 m. S_3 칸 (6.5, 1.0) 은 config/facility_slots_team_trial.yaml,
# 통로는 +y (중앙 y 3.5). InjectLeak 에 오프셋 필드가 없어 좌표를 직접 준다 (synthetic)
LEAK = {'tank_id': 'S_3', 'toward_aisle_m': 1.2, 'xy_m': (6.5, 2.2),
        'note': 'S_3 (6.5,1.0) + 통로 방향(+y) 1.2 m. InjectLeak 오프셋 필드 없음 → 좌표 직접'}
INVENTORY_PERIOD_SEC = 1.0
# synthetic: DB 재고 (시작 상태). 실제 DB 조회 결과가 아니다
INVENTORY = {**{f'N_{i}': {'slot': f'N_{i}', 'volume_l': 0.0} for i in range(1, 5)},
             **{f'S_{i}': {'slot': f'S_{i}', 'volume_l': 900.0} for i in range(1, 5)}}
# 중간 단계부터 시작하는 별도 회차: 앞 회차가 HOLD 로 끝나도 뒤 단계를 검증한다. 시작 상태는 모두 synthetic
_BEFORE_LIFT_N2 = ('S00_initial_state', 'L01_drive_N1', 'L02_align_pickup_N1', 'L03_insert_N1',
                   'L04_lift_N1',
                   'L05_drive_A', 'L06_align_dropoff_A', 'L07_lower_A', 'L08_withdraw_A',
                   'F01_connect_A',
                   'L10_drive_N2', 'L11_align_pickup_N2', 'L12_insert_N2',
                   'L13_hold_before_lift_N2',
                   'M01_open_A', 'M02_home_after_A', 'F02_fill_A')
PRESETS = {
    'from_lift_N2': {
        'done': _BEFORE_LIFT_N2,
        'condition': 'N_1 A 배치·A 배관 연결·A 위 밸브 열림·A 공급 중(300 L), 지게차 N_2 포크 삽입 후 정지, 마스터 홈 정지',
        'lift_xy': (4.8, 5.259), 'master_home': True,
        'stations': {'A': ('CONNECTED', 'FLOWING', 300.0, 'N_1', True), 'B': ('DISCONNECTED',
                                                                              'STOPPED', 0.0, '',
                                                                              False)},
    },
    'from_close_A': {
        'done': _BEFORE_LIFT_N2 + ('F03_cutoff_A', 'L14_lift_N2', 'L15_drive_B',
                                   'L16_align_dropoff_B',
                                   'L17_lower_B', 'L18_withdraw_B', 'L19_drive_initial',
                                   'L20_stopped_initial',
                                   'F04_connect_B', 'M03_open_B', 'F05_fill_B'),
        'condition': 'A 900 L 도달·공급 정지, N_2 B 배치·B 배관 연결·B 위 밸브 열림·B 공급 중(200 L), '
                     '지게차 초기 좌표 정지, 마스터 B 근처 정지 → A 잠금 이동 직전 (유출 대응 검증용)',
        'lift_xy': None, 'master_home': True,
        'stations': {'A': ('CONNECTED', 'STOPPED', 900.0, 'N_1', False), 'B': ('CONNECTED',
                                                                               'FLOWING', 200.0,
                                                                               'N_2', True)},
    },
}
SCENARIOS = ('main', 'no_leak', 'inventory_mismatch', 'from_lift_N2', 'from_close_A',
             'stale_station_A', 'lift_never_stops', 'lift_status_missing',
             'nav_fail_once_home', 'nav_fail_always_home', 'valve_open_A_fail', 'safety_stale',
             'isolation_not_observed')


def load_log_steps(path: Path = LOG_STEPS_FILE) -> dict:
    """로그 추출 파일 → {(action, target): (소요 s, 끝 위치, 출처)}. target 은 N_1, N_2, A."""
    data = json.loads(path.read_text(encoding='utf-8'))
    name = Path(data['source']['path']).name
    out: dict = {}
    slot_of = {'North_1': 'N_1', 'North_2': 'N_2'}
    drop_actions = ('align_dropoff', 'lower', 'withdraw_forks')
    after_lift = False
    for s in data['steps']:
        tank = slot_of[s['ibc_prim'].split('/')[-2]]
        target = (
            'A' if (s['action'] in drop_actions or (s['action'] == 'drive' and after_lift)) else
            tank)
        after_lift = s['action'] == 'lift'
        start = s['start_sim_s']
        source = f'log:{name}#L{s["line"]}'
        if start is None:
            start = SYN['first_drive_start']
            source += '+synthetic_start'
        out[(s['action'], target)] = (s['done_sim_s'] - start, tuple(s['axle_xy_m']), source)
    return out


@dataclass
class _Job:
    cmd: Command
    end_sec: float
    success: bool = True
    code: str = ''
    source: str = 'synthetic'


@dataclass
class _Station:
    pipe: str = 'DISCONNECTED'
    flow: str = 'STOPPED'
    volume_l: float = 0.0
    tank_id: str = ''
    filling: Optional[_Job] = None
    flow_target: str = 'STOPPED'
    flow_change_sec: float = -1.0


@dataclass
class ReplayWorld:
    """가짜 세계. 명령을 받아 정해진 시간 뒤 결과·관측을 만든다."""

    scenario: str = 'main'
    lift_initial_xy: tuple = (8.0, 3.5)
    t: float = 0.0
    lift_xy: tuple = (3.1, 3.0)
    lift_moving: bool = False
    lift_job: Optional[_Job] = None
    lift_from: tuple = (3.1, 3.0)
    lift_to: tuple = (3.1, 3.0)
    lift_start: float = 0.0
    lift_settle_until: float = -1.0
    master_job: Optional[_Job] = None
    stations: dict = field(default_factory=lambda: {'A': _Station(), 'B': _Station()})
    safety: dict = field(default_factory=lambda: {'mode': 'CLEAR', 'leak_phase': '',
                                                  'dispatch_allowed': True,
                                                  'safety_confirmed': True})
    timeline: list = field(default_factory=list)     # (t, fn, label)
    events: list = field(default_factory=list)
    violations: list = field(default_factory=list)
    nav_failures_left: int = 0
    leak_started: bool = False

    def __post_init__(self) -> None:
        self.log_steps = load_log_steps()
        if self.scenario == 'nav_fail_once_home':
            self.nav_failures_left = 1
        elif self.scenario == 'nav_fail_always_home':
            self.nav_failures_left = 99

    def note(self, event: str, source: str, **detail) -> None:
        self.events.append({'t_sec': round(self.t, 2), 'event': event, 'source': source, **detail})

    # ---- 명령 -------------------------------------------------------------------------------

    def apply(self, cmd: Command) -> None:
        if cmd.kind == CmdKind.LIFT_STEP:
            self._lift(cmd)
        elif cmd.kind in (CmdKind.OPEN_VALVE, CmdKind.CLOSE_VALVE, CmdKind.MASTER_HOME):
            self._master(cmd)
        elif cmd.kind == CmdKind.FACILITY_OP:
            self._facility(cmd)
        elif cmd.kind == CmdKind.CUTOFF:
            self._cutoff(cmd.args['station_id'], 'coordinator')
            self.results.append((cmd.command_id, True, 'ACCEPTED', 'synthetic'))
            # 응답 = 접수 (정지 확인 아님)
        elif cmd.kind == CmdKind.STOP_MANAGER:
            self.note('manager_stop_requested', 'coordinator')

    def _lift(self, cmd: Command) -> None:
        if self.master_job is not None:
            self.violations.append(f'{self.t:.1f}s 마스터 이동 중 지게차 명령 {cmd.step_id}')
        action, target = cmd.args['action'], cmd.args['target']
        if target == 'lift_initial':
            dur, end_xy, src = SYN['drive_lift_initial'], self.lift_initial_xy, 'synthetic'
        elif (action, target) in self.log_steps:
            dur, end_xy, src = self.log_steps[(action, target)]
        else:
            # N_2 인양·B 하역은 로그가 없다: N_1·A 의 같은 동작 시간을 재사용 (B 는 y 를 옮김)
            ref_target = 'A' if target == 'B' else 'N_1'
            key = (action, ref_target)
            if key not in self.log_steps:     # 반납(작업장 인양·제자리 하역): 같은 동작의 아무 기록
                key = next((k for k in self.log_steps if k[0] == action), None)
            if key is None:
                self.log_steps[(action, target)] = (SYN['drive_lift_initial'], self.lift_xy,
                                                    'synthetic')
                key = (action, target)
            dur, end_xy, src = self.log_steps[key]
            if target == 'B':
                end_xy = (end_xy[0], AISLE_MIRROR_Y_M - end_xy[1])
            elif action in ('insert_forks', 'lift'):
                end_xy = (end_xy[0] + (4.8 - 3.1), end_xy[1])   # N_2 는 N_1 보다 x 1.7 m
            src = f'synthetic(reuse {src})'
        self.lift_job = _Job(cmd, self.t + dur, source=src)
        self.lift_from, self.lift_to, self.lift_start = self.lift_xy, end_xy, self.t
        self.lift_moving = True

    def _master(self, cmd: Command) -> None:
        if self.lift_moving:
            self.violations.append(f'{self.t:.1f}s 지게차 이동 중 마스터 명령 {cmd.step_id}')
        if self.safety['mode'] == 'LEAK_RESPONSE' and not self.safety['dispatch_allowed']:
            self.violations.append(f'{self.t:.1f}s 누출 격리 중 마스터 명령 {cmd.step_id}')
        kind = cmd.kind
        dur = SYN['master_home'] if kind == CmdKind.MASTER_HOME else SYN[
            'valve_open' if kind == CmdKind.OPEN_VALVE else 'valve_close']
        job = _Job(cmd, self.t + dur)
        if (
                kind == CmdKind.MASTER_HOME and cmd.step_id == 'M02_home_after_A' and
                self.nav_failures_left > 0):
            self.nav_failures_left -= 1
            job.end_sec, job.success, job.code = self.t + 3.0, False, 'NO_SAFE_PATH'
        if (
                kind == CmdKind.OPEN_VALVE and self.scenario == 'valve_open_A_fail' and cmd.step_id
                == 'M01_open_A'):
            job.success, job.code = False, 'VALVE_NOT_TURNED'
        self.master_job = job
        if cmd.step_id == 'M04_close_A' and self.scenario not in ('no_leak', 'finish') \
                and not self.leak_started:
            self.timeline.append((self.t + SYN['leak_after_close_a_sent'], self._inject_leak,
                                  'leak_inject'))

    def _facility(self, cmd: Command) -> None:
        sid, op = cmd.args['station_id'], cmd.args['operation']
        st = self.stations[sid]
        if op == 'CONNECT':
            st.tank_id = cmd.args['tank_id']

            def connected(st=st, cmd=cmd) -> None:
                st.pipe = 'CONNECTED'
                self.results.append((cmd.command_id, True, '',
                                     'code:fake_fill_facility.PIPE_MOTION_SEC'))
            self.timeline.append((self.t + PIPE_MOTION_SEC, connected, f'pipe_{sid}'))
        elif op == 'DISCONNECT':
            def folded(st=st, cmd=cmd) -> None:
                st.pipe = 'DISCONNECTED'
                self.results.append((cmd.command_id, True, '',
                                     'code:fake_fill_facility.PIPE_MOTION_SEC'))
            self.timeline.append((self.t + PIPE_MOTION_SEC, folded, f'fold_{sid}'))
        elif op == 'FILL':
            st.filling = _Job(cmd, float('inf'), source='code:fake_fill_facility')
            st.flow_target, st.flow_change_sec = 'FLOWING', self.t + SYN['flow_change']

    def _cutoff(self, sid: str, by: str) -> None:
        st = self.stations[sid]
        st.flow_target, st.flow_change_sec = 'STOPPED', self.t + SYN['flow_change']
        if st.filling is not None:
            self.results.append((st.filling.cmd.command_id, False, 'SUPPLY_CUTOFF', 'synthetic'))
            st.filling = None
        self.note('cutoff_received', by, station_id=sid)

    # ---- 누출 (synthetic: 매니저 safety_supervisor·leak_response 흉내) ---------------------------

    def _inject_leak(self) -> None:
        self.leak_started = True
        self.note('leak_injected', 'synthetic', **LEAK)
        self.timeline.append((self.t + SYN['cctv_detect'], self._cctv, 'cctv'))

    def _cctv(self) -> None:
        self.pending_leak_event = {'stage': 'detected', 'tank_id': LEAK['tank_id'],
                                   'camera': 'cctv',
                                   'x_m': LEAK['xy_m'][0], 'y_m': LEAK['xy_m'][1]}
        self.timeline.append((self.t + SYN['tm_isolate'], self._tm_isolate, 'tm_isolate'))

    def _tm_isolate(self) -> None:
        self.safety.update(mode='LEAK_RESPONSE', leak_phase='ISOLATING', dispatch_allowed=False,
                           safety_confirmed=False)
        for sid in ('A', 'B'):
            if not (sid == 'B' and self.scenario == 'isolation_not_observed'):
                self._cutoff(sid, 'synthetic:tm_safety_supervisor')
        if self.master_job is not None:                 # 매니저가 마스터를 세운다: 진행 중 밸브 잠금은 실패로 끝남
            self.results.append((self.master_job.cmd.command_id, False, 'PREEMPTED_BY_LEAK',
                                 'synthetic'))
            self.master_job = None
        t = self.t + 1.0
        steps = [('INSPECT_SOURCE', SYN['inspect_source']), ('AWAIT_TOOL', SYN['await_tool']),
                 ('CLEANING',
                  SYN['nav2_approach'] + SYN['wrist_cv'] + SYN['clean'] + SYN['reinspect']),
                 ('DONE', 0.0)]
        self.timeline.append((t, lambda: self.safety.update(safety_confirmed=True), 'tm_confirm'))
        for phase, dur in steps:
            self.timeline.append((t, lambda p=phase: self._leak_phase(p), f'phase_{phase}'))
            t += dur
        self.timeline.append((t + SYN['operator_approval'], self._approve, 'approve'))

    def _leak_phase(self, phase: str) -> None:
        self.safety['leak_phase'] = phase
        self.note('leak_phase', 'synthetic:leak_response', phase=phase,
                  detail={'CLEANING': 'Nav2 접근 → 손목 CV → 청소 → 재검사 (synthetic 시간)'}.get(phase, ''))
        self.master_cleaning = phase == 'CLEANING'
        if phase == 'DONE':
            self.safety.update(mode='RECOVERING')

    def _approve(self) -> None:
        self.note('operator_recovery_approved', 'synthetic:operator')
        self.safety.update(mode='CLEAR', leak_phase='', dispatch_allowed=True)

    # ---- 시간 진행 --------------------------------------------------------------------------

    def step(self) -> None:
        self.t = round(self.t + DT_SEC, 6)
        due = [e for e in self.timeline if e[0] <= self.t]
        self.timeline = [e for e in self.timeline if e[0] > self.t]
        for _, fn, _ in sorted(due, key=lambda e: e[0]):
            fn()
        job = self.lift_job
        if job is not None:
            frac = min(1.0, (self.t - self.lift_start) / max(job.end_sec - self.lift_start, 1e-6))
            self.lift_xy = tuple(a + (b - a) * frac for a, b in zip(self.lift_from, self.lift_to))
            if self.t >= job.end_sec:
                self.results.append((job.cmd.command_id, True, '', job.source))
                self.lift_job, self.lift_settle_until = None, self.t + SETTLE_SEC
        if self.lift_job is None and self.lift_moving and self.t >= self.lift_settle_until:
            self.lift_moving = False
        if self.master_job is not None and self.t >= self.master_job.end_sec:
            j = self.master_job
            self.results.append((j.cmd.command_id, j.success, j.code, 'synthetic'))
            self.master_job = None
        for sid, st in self.stations.items():
            if st.flow_change_sec >= 0 and self.t >= st.flow_change_sec:
                st.flow, st.flow_change_sec = st.flow_target, -1.0
            if sid == 'B' and self.leak_started and self.scenario == 'isolation_not_observed':
                st.flow = 'FLOWING'          # B 공급이 멈추지 않는 고장 (차단 미확인)
            if st.flow == 'FLOWING' and st.filling is not None:
                target = float(st.filling.cmd.args['target_l'])
                st.volume_l = min(target, st.volume_l + FULL_L / FILL_SEC_PER_TANK * DT_SEC)
                if st.volume_l >= target:      # 시설도 목표량에서 스스로 멈춘다 (fake_fill_facility 와 같음)
                    self.results.append((st.filling.cmd.command_id, True, '',
                                         'code:fake_fill_facility'))
                    st.filling = None
                    st.flow_target, st.flow_change_sec = 'STOPPED', self.t + SYN['flow_change']

    def master_motion(self) -> str:
        cleaning = getattr(self, 'master_cleaning', False)
        return 'MOVING' if (self.master_job is not None or cleaning) else 'STOPPED'


SCENARIO_FLAGS = {'finish': {'finish_cycle': True, 'resume_after_leak': False},
                  'resume': {'finish_cycle': True, 'resume_after_leak': True}}


def _due(t: float, period: float) -> bool:
    return abs((t / period) - round(t / period)) < 1e-6


def run(scenario: str = 'main', out_dir: Optional[Path] = None) -> dict:
    """시나리오 하나를 끝까지 돌리고 요약을 돌려준다. out_dir 이 있으면 jsonl·요약을 쓴다."""
    params = yaml.safe_load(
        CONFIG_FILE.read_text(encoding='utf-8'))['demo_sequence']['ros__parameters']
    # 기존 시나리오는 마무리·재개 없이 (예전 순서) 시험한다. finish·resume 만 켠다
    flags = SCENARIO_FLAGS.get(scenario, {'finish_cycle': False, 'resume_after_leak': False})
    cfg = config_from_params({**params, **flags, 'run_id': f'replay-{scenario}'})
    initial = xy_param(params['lift_initial_xy_m'], 'lift_initial_xy_m')
    seq = DemoSequence(cfg, lift_initial_xy_m=initial,
                       initial_tolerance_m=float(params['lift_initial_tolerance_m']))
    world = ReplayWorld(scenario=scenario, lift_initial_xy=initial)
    world.lift_xy = world.lift_from = world.lift_to = initial   # 지게차는 초기 지정 좌표에서 시작 (스토리 시작 상태)
    inventory = {k: dict(v) for k, v in INVENTORY.items()}
    if scenario == 'inventory_mismatch':
        inventory['N_2']['slot'] = 'B'                          # DB 상 N_2 가 이미 B 에 있음 → 시작 거부
    preset = PRESETS.get(scenario)
    if preset is not None:
        if preset['lift_xy'] is not None:
            world.lift_xy = world.lift_from = world.lift_to = preset['lift_xy']
        for sid, (pipe, flow, volume, tank, filling) in preset['stations'].items():
            st = world.stations[sid]
            st.pipe, st.flow, st.flow_target, st.volume_l, st.tank_id = (
                pipe, flow, flow, volume, tank)
            if filling:
                fake = Command(f'preset/fill_{sid}', 'preset', CmdKind.FACILITY_OP,
                               {'operation': 'FILL', 'station_id': sid, 'tank_id': tank,
                                'target_l': cfg.target_fill_l})
                st.filling = _Job(fake, float('inf'), source='synthetic:preset')
        for tank_id, sid in (('N_1', 'A'), ('N_2', 'B')):
            if world.stations[sid].tank_id == tank_id:
                inventory[tank_id] = {'slot': sid, 'volume_l': world.stations[sid].volume_l}
        world.note('preset_start', 'synthetic:preset', condition=preset['condition'])
    world.results = []
    world.pending_leak_event = None

    def do(cmds: list) -> None:
        for cmd in cmds:
            world.apply(cmd)

    if preset is not None:
        do(seq.start(world.t, preset['done'], preset['condition']))
    else:
        do(seq.start(world.t))
    while world.t < END_SEC and seq.mode in (Mode.NORMAL, Mode.LEAK):
        world.step()
        t = world.t
        results, world.results = world.results, []
        for command_id, ok, code, src in results:
            do(seq.on_result(t, command_id, ok, code, '', source=src))
        if world.pending_leak_event is not None:
            ev, world.pending_leak_event = world.pending_leak_event, None
            do(seq.on_leak_event(t, ev['stage'], {k: v for k, v in ev.items() if k != 'stage'},
                                 source='synthetic:cctv'))
        stale_a = scenario == 'stale_station_A' and seq.step_states().get('F02_fill_A') == 'DONE' \
            and world.stations['A'].volume_l > 300.0
        if _due(t, STATION_PERIOD_SEC):
            for sid, st in world.stations.items():
                if sid == 'A' and (stale_a or getattr(world, 'a_stale', False)):
                    world.a_stale = True
                    continue
                src = (
                    'code:fake_fill_facility' if st.filling or st.pipe == 'CONNECTED' else
                    'synthetic')
                do(seq.on_station(t, sid, st.flow, st.pipe, st.volume_l, st.tank_id, source=src))
        lift_silent = (
            scenario == 'lift_status_missing' and seq.step_states().get('L12_insert_N2') == 'DONE')
        if _due(t, ROBOT_PERIOD_SEC):
            if not lift_silent:
                motion = 'STOPPED' if not world.lift_moving else 'MOVING'
                if (
                        scenario == 'lift_never_stops' and seq.step_states().get('L12_insert_N2')
                        == 'DONE'):
                    motion = 'MOVING'
                src = world.lift_job.source if world.lift_job else 'synthetic'
                do(seq.on_robot(t, 'lift', motion, world.lift_xy, source=src))
            do(seq.on_robot(t, 'master', world.master_motion(), None, source='synthetic'))
        if _due(t, INVENTORY_PERIOD_SEC):
            do(seq.on_inventory(t, inventory, source='synthetic:db'))
        safety_silent = scenario == 'safety_stale' and t > 200.0
        if _due(t, SAFETY_PERIOD_SEC) and not safety_silent:
            s = world.safety
            do(seq.on_safety(t, s['mode'], s['leak_phase'], s['dispatch_allowed'],
                             s['safety_confirmed'],
                             source='synthetic:tm_emulation'))
        do(seq.tick(t))
    times = {}
    for rec in seq.records:
        times.setdefault(rec['event'], rec['t_sec'])
    summary = {
        'scenario': scenario, 'final_mode': seq.mode.name, 'hold_reason': seq.hold_reason,
        'end_sim_sec': world.t, 'milestones': sorted(seq.milestones()),
        'first_times_sec': times, 'step_states': seq.step_states(),
        'interlock_violations': world.violations,
        'physical': '미확인 (재생·가짜 세계 시험. Isaac 물리 결과 아님)',
        'sources': {'log': str(LOG_STEPS_FILE.relative_to(PKG_DIR.parent.parent)),
                    'code': 'isaac_sim/scripts/fake_fill_facility.py', 'synthetic': SYN,
                    'leak': LEAK},
    }
    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        with (out_dir / 'coordinator_records.jsonl').open('w', encoding='utf-8') as f:
            for rec in seq.records:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        with (out_dir / 'world_events.jsonl').open('w', encoding='utf-8') as f:
            for rec in world.events:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        (out_dir / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=1),
                                              encoding='utf-8')
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description='시연 순서 재생 시험 (물리 미확인)')
    parser.add_argument('--scenario', default='main', choices=SCENARIOS + ('all',))
    parser.add_argument('--out', type=Path, default=None)
    args = parser.parse_args()
    for name in (SCENARIOS if args.scenario == 'all' else (args.scenario,)):
        summary = run(name, None if args.out is None else args.out / name)
        print(f'{name:24s} {summary["final_mode"]:10s} t={summary["end_sim_sec"]:7.1f}s '
              f'hold="{summary["hold_reason"]}" violations={len(summary["interlock_violations"])}')


if __name__ == '__main__':
    main()
