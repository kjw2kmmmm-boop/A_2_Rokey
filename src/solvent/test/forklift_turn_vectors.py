"""Orca 독립 평가자가 설계한 결정적 90도 합격 벡터와 불변식."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from math import atan2, cos, degrees, isfinite, radians, sin

import numpy as np

# ---------------------------------------------------------------- 기준 수치
CFG = {
    'timeout_sec': 12.0,            # 기존 값 유지
    'max_age_sec': 0.25,            # 모든 입력(yaw, stopped, clear, frame, load)의 now 대비 최대 나이
    'max_sample_gap_sec': 0.25,     # 연속된 새 yaw 샘플 stamp 간격 상한 (90도 관측 공백 차단)
    'max_yaw_rate_dps': 30.0,       # 물리 상한. 이를 넘는 샘플 간 변화는 점프로 보고 실패
    'angle_tolerance_deg': 3.0,     # 목표 90도 허용 오차, 역방향·overshoot 한계
    'stop_hold_sec': 0.5,           # 정지 유지 시간(stopped=True가 독립 stamp로 연속)
    'stop_yaw_drift_deg': 0.5,      # 정지 유지 중 허용 yaw 변화. 넘으면 유지 시간 재시작
    'required_camera_id': 'rear',   # 회전 후 노란선을 확인할 '진행 방향' 카메라 (방향별 config)
}
NOMINAL_RATE_DPS = 14.0   # 0.7°/샘플: 87°(=90-tol) 경계에 정확히 걸리지 않게(경계는 N-BOUND에서 따로)
HZ = 20.0
DT = 1.0 / HZ

# 실패 사유 범주 (구현은 자기 reason 문자열 → 범주 매핑을 adapter에 제공)
GAP, RATE, INVALID, STALE, ORDER, AREA, DIRECTION, TIMEOUT, LOAD = (
    'GAP', 'RATE', 'INVALID_YAW', 'STALE', 'TIME_ORDER', 'AREA_NOT_CLEAR',
    'WRONG_DIR_OR_OVERSHOOT', 'TIMEOUT', 'LOAD')


# ---------------------------------------------------------------- 합성 카메라 원본
def _frame_rgb(kind: str) -> np.ndarray:
    rgb = np.full((160, 240, 3), 86, np.uint8)
    if kind == 'line':          # 중앙 점선(창고 중심선), 정렬됨
        for y0 in range(0, 160, 20):
            rgb[y0:y0 + 14, 116:124] = (242, 171, 15)
    elif kind == 'offset':      # 노란선은 있으나 정렬 아님(근거리 x 0.70)
        rgb[:, 164:172] = (242, 171, 15)
    elif kind == 'two_lines':   # 교차·복수 후보
        rgb[:, 60:68] = (242, 171, 15)
        rgb[:, 170:178] = (242, 171, 15)
    elif kind == 'pole':        # 노란 수직 기둥(실선, 폭 10 px). 이전 감사 J2/CE-A
        rgb[20:150, 115:125] = (230, 190, 30)
    elif kind != 'blank':
        raise ValueError(kind)
    return rgb


_RGB_CACHE: dict[str, np.ndarray] = {}


def rgb_of(kind: str) -> np.ndarray:
    if kind not in _RGB_CACHE:
        _RGB_CACHE[kind] = _frame_rgb(kind)
        _RGB_CACHE[kind].setflags(write=False)
    return _RGB_CACHE[kind]


# ---------------------------------------------------------------- 중립 입력
@dataclass(frozen=True)
class Frame:
    camera_id: str
    seq: int            # 카메라별 단조 증가 프레임 번호
    stamp: float        # 촬영 시각(sim time, s)
    kind: str           # 합성 영상 종류 → rgb_of(kind)


@dataclass(frozen=True)
class Sample:
    now: float
    yaw_deg: float | None          # 센서가 보고한 yaw(deg). 래핑 표현은 벡터가 결정
    yaw_stamp: float | None
    stopped: bool | None
    stopped_stamp: float | None
    clear: bool | None
    clear_stamp: float | None
    frame: Frame | None = None


def wrap180(deg: float) -> float:
    r = radians(deg)
    return degrees(atan2(sin(r), cos(r)))


@dataclass
class Expect:
    status: set[str]                     # 허용 최종 상태
    reasons: set[str] | None = None      # failed일 때 허용 범주(None = 검사 안 함)
    progress_deg: float | None = None    # complete일 때 |progress-값| <= tol
    no_turn_cmd: bool = False            # 시퀀스 전체에서 회전 명령 금지
    latched_after: float | None = None   # 이 now 이후 status는 계속 failed, 사유 불변
    vision_gated: bool = False           # 비전 형상 규칙 합의 전(실패해도 회전 판정기 탓 아님)


@dataclass
class Vector:
    vid: str
    category: str
    direction: str
    desc: str
    samples: list[Sample]
    expect: Expect
    started_sec: float = 0.0
    cfg: dict = field(default_factory=lambda: dict(CFG))


# ---------------------------------------------------------------- 시퀀스 생성기
class Seq:
    """정상 시퀀스를 만들고, 벡터별 변형을 끼워 넣는 작은 빌더."""

    def __init__(self, direction: str, start_deg: float, *, t0: float = 0.0,
                 rate_dps: float = NOMINAL_RATE_DPS, camera: str = 'rear',
                 yaw_repr=wrap180) -> None:
        self.sign = 1.0 if direction == 'left' else -1.0
        self.t = t0
        self.truth = start_deg
        self.start = start_deg
        self.rate = rate_dps
        self.camera = camera
        self.seq = {'rear': 100, 'lower_front': 500, 'upper_front': 900}
        self.yaw_repr = yaw_repr
        self.out: list[Sample] = []

    def _frame(self, kind: str, cam: str | None = None, stamp: float | None = None) -> Frame:
        cam = cam or self.camera
        self.seq[cam] += 1
        return Frame(cam, self.seq[cam], self.t if stamp is None else stamp, kind)

    def emit(self, stopped: bool, frame_kind: str | None = 'line', **over) -> Sample:
        frame = self._frame(frame_kind) if frame_kind else None
        s = Sample(self.t, self.yaw_repr(self.truth), self.t, stopped, self.t, True, self.t,
                   frame)
        if over:
            s = replace(s, **over)
        self.out.append(s)
        return s

    def hold(self, seconds: float, frame_kind: str | None = 'line') -> None:
        for _ in range(int(round(seconds / DT)) + 1):
            self.emit(True, frame_kind)
            self.t = round(self.t + DT, 9)

    def turn_to(self, target_rel_deg: float, frame_kind: str | None = 'line',
                rate_dps: float | None = None) -> None:
        rate = rate_dps or self.rate
        goal = self.start + self.sign * target_rel_deg
        while abs(goal - self.truth) > 1e-9:
            step = min(rate * DT, abs(goal - self.truth))
            self.truth += math.copysign(step, goal - self.truth)
            self.emit(False, frame_kind)
            self.t = round(self.t + DT, 9)

    def nominal(self) -> list[Sample]:
        self.hold(0.6)            # 초기 정지 유지 (+ 회전 전 정렬선 프레임: 재사용 금지 대상)
        self.turn_to(90)
        self.hold(0.8)            # 정지 유지 후 새 프레임
        return self.out


def nominal(direction: str, start_deg: float, **kw) -> list[Sample]:
    return Seq(direction, start_deg, **kw).nominal()


# ---------------------------------------------------------------- 벡터 정의
COMPLETE = Expect({'complete'}, progress_deg=90.0)
NOT_COMPLETE = {'wait_start', 'turning', 'settling', 'failed'}


def build_vectors() -> list[Vector]:
    V: list[Vector] = []
    add = V.append

    # --- N: 좌우 정상 회전, yaw wrap ---------------------------------------
    for d in ('left', 'right'):
        for start in (0.0, 90.0, -90.0, 179.0, -179.0, 135.0, -135.0):
            add(Vector(f'N-{d[0].upper()}{start:+.0f}', 'normal', d,
                       f'{d} 90° from {start}° @14°/s 20Hz, ±180° 경계 통과 포함', nominal(d, start),
                       COMPLETE))
    add(Vector('N-L-0to360', 'wrap', 'left', 'yaw를 [0,360) 표현으로 보고(350°→80°)',
               nominal('left', 350.0, yaw_repr=lambda x: x % 360.0), COMPLETE))
    add(Vector('N-R-pm180', 'wrap', 'right',
               '경계에서 +180과 -180 표현을 번갈아 보고(같은 각)',
               nominal('right', -150.0,
                       yaw_repr=lambda x: (180.0 if abs(wrap180(x)) == 180.0 else wrap180(x))),
               COMPLETE))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90, rate_dps=15.0)
    seq.hold(0.8)
    add(Vector('N-L-bound87', 'normal', 'left',
               '15°/s(0.75°/샘플): progress가 정확히 87.0°(=90-tol)를 지난 뒤 90°에서 정지',
               seq.out, COMPLETE))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90, rate_dps=29.0)
    seq.hold(0.8)
    add(Vector('N-L-29dps', 'normal', 'left', '상한 바로 아래 29°/s 회전', seq.out, COMPLETE))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90)
    seq.out = seq.out  # 10Hz 다운샘플(간격 0.1s)
    seq.hold(0.8)
    add(Vector('N-L-10Hz', 'normal', 'left', '10Hz 샘플(간격 0.10s)', seq.out[::2], COMPLETE))

    # --- G: 관측 공백 ------------------------------------------------------
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(5)                       # 회전 시작 확인
    seq.t = round(seq.t + 5.9, 9)        # 5.9s 관측 공백 동안 실제 누적 450°
    seq.truth = 450.0
    seq.hold(0.8)                        # 정지 + 정렬 프레임 (wrap 표현으로는 90°)
    add(Vector('G1-450-gap', 'gap', 'left', 'CE-A2: 5.9s 관측 공백 중 450° 회전(=90° 앨리어스)',
               seq.out, Expect({'failed'}, {GAP, RATE})))

    # 공백 0.30s: 샘플 하나 누락 + 지연. 이동량은 물리적으로 가능(4.5°)하지만 공백 상한 위반
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 30
    out = s[:k]
    for x in s[k + 5:]:
        out.append(replace(x, now=x.now + 0.05, yaw_stamp=x.yaw_stamp + 0.05,
                           stopped_stamp=x.stopped_stamp + 0.05, clear_stamp=x.clear_stamp + 0.05,
                           frame=replace(x.frame, stamp=x.frame.stamp + 0.05)
                           if x.frame else None))
    add(Vector('G2-gap-0.30', 'gap', 'left', '회전 중 yaw 샘플 0.30s 공백(4샘플 누락)', out,
               Expect({'failed'}, {GAP, STALE})))
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 30
    add(Vector('G3-gap-0.20', 'gap', 'left', '공백 0.20s(상한 이하): 정상 완료돼야 함(경계 통과)',
               s[:k] + s[k + 3:], COMPLETE))
    s = nominal('left', 0.0)
    k = len(s) - 10
    add(Vector('G4-settle-gap', 'gap', 'left', '정지 유지 중 0.5s 공백 후 샘플 재개',
               s[:k] + [replace(x, now=x.now + 0.5, yaw_stamp=x.yaw_stamp + 0.5,
                                stopped_stamp=x.stopped_stamp + 0.5,
                                clear_stamp=x.clear_stamp + 0.5,
                                frame=replace(x.frame, stamp=x.frame.stamp + 0.5))
                        for x in s[k:]],
               Expect({'failed'}, {GAP, STALE})))

    # --- J: 물리적으로 과도한 점프 -----------------------------------------
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.truth = 88.0
    seq.emit(True)          # 0.05s 만에 88°(1760°/s), 이미 stopped
    seq.t += DT
    seq.truth = 90.0
    seq.hold(0.8)
    add(Vector('J1-88deg-step', 'jump', 'left', 'CE-A: 한 샘플에 88° 점프 후 정지+정렬선',
               seq.out, Expect({'failed'}, {RATE})))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.truth = -270.0      # 실제 우회전 270° = wrap 상 좌 90°
    seq.emit(True)
    seq.t += DT
    seq.hold(0.8)
    add(Vector('J2-270R-alias', 'jump', 'left', 'C1: 우 270°가 한 샘플에 들어와 좌 90°로 앨리어스',
               seq.out, Expect({'failed'}, {RATE})))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90, rate_dps=60.0)
    seq.hold(0.8)
    add(Vector('J3-60dps', 'jump', 'left', '지속 60°/s(상한 2배)', seq.out,
               Expect({'failed'}, {RATE})))
    s = nominal('right', 10.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 20
    s[k] = replace(s[k], yaw_deg=wrap180(s[k].yaw_deg - 20.0))   # 단발 스파이크
    add(Vector('J4-spike', 'jump', 'right', '회전 중 단발 -20° 스파이크 후 원복', s,
               Expect({'failed'}, {RATE})))
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    for bad in (float('nan'), float('inf')):
        t = list(s)
        t[k] = replace(t[k], yaw_deg=bad)
        add(Vector(f'J5-{bad}', 'jump', 'left', f'회전 중 yaw={bad}', t,
                   Expect({'failed'}, {INVALID})))
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    t = list(s)
    t[k] = replace(t[k], yaw_stamp=t[k - 1].yaw_stamp, yaw_deg=t[k].yaw_deg + 2)
    add(Vector('J6-same-stamp-diff-yaw', 'jump', 'left', '같은 yaw stamp에 다른 yaw 값', t,
               Expect({'failed'}, {INVALID, ORDER})))

    # --- S: 정지 유지 --------------------------------------------------------
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90)
    seq.emit(True, None)
    seq.t += 1e-6
    seq.emit(False, 'line')
    add(Vector('S1-single-stop', 'stop_hold', 'left', 'C4: 정지 1샘플 + 1µs 뒤 정렬 프레임',
               seq.out, Expect(NOT_COMPLETE - {'complete'})))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90)
    seq.hold(0.3)             # 0.3s만 유지(부족)
    add(Vector('S2-short-hold', 'stop_hold', 'left', '정지 0.3s 유지 + 매 샘플 정렬 프레임',
               seq.out, Expect({'settling'})))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(89.0)
    for _ in range(14):       # stopped=True라고 보고하지만 yaw가 2°/s로 계속 움직임(90.4°까지)
        seq.truth += 0.1
        seq.emit(True, 'line')
        seq.t = round(seq.t + DT, 9)
    add(Vector('S3-stopped-but-moving', 'stop_hold', 'left',
               'C9 변형: stopped=True인데 yaw가 정지 허용 drift 이상 변화', seq.out,
               Expect({'settling', 'failed'})))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90)
    seq.hold(0.3)
    seq.emit(False, None)     # 정지 해제 1샘플 → 유지 시간 리셋
    seq.t = round(seq.t + DT, 9)
    seq.hold(0.3, None)       # 리셋 후 0.3s, 프레임 없음 → 앞선 유지 구간 프레임만 존재
    add(Vector('S4-hold-reset', 'stop_hold', 'left',
               '유지 중 stopped=False 1샘플로 리셋, 리셋 전 프레임만 존재', seq.out,
               Expect({'settling'})))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90)
    seq.hold(0.55, None)
    seq.emit(True, 'line')
    add(Vector('S5-hold-boundary', 'stop_hold', 'left', '정지 0.55s 유지 직후 첫 새 프레임 → 완료',
               seq.out, COMPLETE))
    seq = Seq('left', 0.0)
    seq.emit(False, 'line')
    seq.t = round(seq.t + DT, 9)
    seq.turn_to(30)
    add(Vector('S6-no-initial-stop', 'stop_hold', 'left',
               '처음부터 움직이는 중(초기 정지 없음): 회전 명령 금지', seq.out,
               Expect({'wait_start', 'failed'}, no_turn_cmd=True)))
    seq = Seq('left', 0.0)
    seq.hold(0.2)
    add(Vector('S7-short-initial-stop', 'stop_hold', 'left',
               '초기 정지 0.2s만: 회전 명령 금지', seq.out,
               Expect({'wait_start'}, no_turn_cmd=True)))

    # --- C: 최신 방향별 카메라 원본 -----------------------------------------
    def settle_frames(fn) -> list[Sample]:
        seq = Seq('left', 0.0)
        seq.hold(0.6)
        seq.turn_to(90)
        seq.hold(0.8, None)
        out = list(seq.out)
        start_hold = next(i for i in range(len(out) - 1, -1, -1) if not out[i].stopped) + 1
        for i in range(start_hold, len(out)):
            out[i] = replace(out[i], frame=fn(seq, out[i], i - start_hold))
        return out, seq
    out, _ = settle_frames(lambda q, x, j: Frame('lower_front', 600 + j, x.now, 'line'))
    add(Vector('C1-wrong-camera', 'camera', 'left', '정렬 프레임이 지정 외 카메라(lower_front)에서만 옴',
               out, Expect({'settling'})))
    pre = Seq('left', 0.0)
    pre_frame = pre._frame('line')          # 회전 전 프레임 seq
    out, _ = settle_frames(lambda q, x, j: replace(pre_frame, stamp=x.now))
    add(Vector('C2-reused-preturn', 'camera', 'left',
               'CE-C: 회전 전 프레임(seq 동일)을 stamp만 새로 붙여 재전송', out,
               Expect({'settling'})))
    out, _ = settle_frames(lambda q, x, j: Frame('rear', 2000 + j, x.now - 0.6, 'line'))
    add(Vector('C3-captured-in-motion', 'camera', 'left',
               '프레임 stamp가 정지 유지 시작 이전(회전 중 촬영, 늦게 도착; age 0.6s)', out,
               Expect({'settling', 'failed'})))
    out, _ = settle_frames(lambda q, x, j: Frame('rear', 2000 + j, x.now + 0.05, 'line'))
    add(Vector('C4-future-frame', 'camera', 'left', '프레임 stamp가 now보다 0.05s 미래', out,
               Expect({'settling', 'failed'}, {ORDER, STALE})))
    for kind in ('offset', 'two_lines', 'blank'):
        out, _ = settle_frames(lambda q, x, j, kind=kind: Frame('rear', 2000 + j, x.now, kind))
        add(Vector(f'C5-{kind}', 'camera', 'left', f'지정 카메라 새 프레임이지만 {kind}', out,
                   Expect({'settling'})))
    out, _ = settle_frames(lambda q, x, j: Frame('rear', 2000, x.now, 'line'))
    add(Vector('C6-frozen-seq', 'camera', 'left',
               '정지 중 같은 seq(2000)를 stamp만 갱신해 반복(카메라 동결)', out,
               Expect({'settling'})))   # 첫 2000은 유지 시작 시점 → 유지 미충족, 이후 동일 seq = 동결
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90)
    seq.hold(0.5, None)       # 정지 유지 중 프레임 없음(마지막 now = 시작+0.55)
    hold_start = next(x.now for x in reversed(seq.out) if not x.stopped) + DT
    seq.emit(True, None, frame=Frame('rear', 3000, round(hold_start + 0.35, 9), 'line'))
    add(Vector('C8-captured-mid-hold', 'camera', 'left',
               '유지 완료 뒤 도착했지만 유지 도중(시작+0.35s) 촬영된 새 프레임(age 0.2s)', seq.out,
               Expect({'settling'})))
    out, _ = settle_frames(lambda q, x, j: Frame('rear', 2000 + j, x.now, 'pole'))
    add(Vector('C7-yellow-pole', 'camera', 'left', 'J2: 노란 수직 기둥을 선으로 오인',
               out, Expect({'settling'}, vision_gated=True)))

    # --- T: 독립 timestamp ---------------------------------------------------
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    t = [replace(x, clear_stamp=s[k].clear_stamp) if i >= k else x for i, x in enumerate(s)]
    add(Vector('T1-stale-clear', 'timestamp', 'left',
               'swept_area_clear=True 값이 회전 중 갱신 안 됨(stamp 고정)', t,
               Expect({'failed'}, {STALE, AREA})))
    s = nominal('left', 0.0)
    k = next(i for i in range(len(s) - 1, -1, -1) if not s[i].stopped) + 1
    t = [replace(x, stopped_stamp=s[k].stopped_stamp) if i >= k else x for i, x in enumerate(s)]
    add(Vector('T2-stale-stopped', 'timestamp', 'left',
               'stopped stamp가 유지 시작 시점에 고정(값만 True 반복)', t,
               Expect({'settling', 'failed'}, {STALE})))
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    t = [replace(x, yaw_stamp=s[k].yaw_stamp, yaw_deg=s[k].yaw_deg) if i >= k else x
         for i, x in enumerate(s)]
    add(Vector('T3-frozen-yaw', 'timestamp', 'left', 'CE-D: yaw 샘플 동결(같은 stamp·값 반복)', t,
               Expect({'failed'}, {STALE, GAP})))
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    t = list(s)
    t[k] = replace(t[k], yaw_stamp=t[k - 2].yaw_stamp)
    add(Vector('T4-yaw-stamp-regress', 'timestamp', 'left', 'yaw stamp 역행', t,
               Expect({'failed'}, {ORDER, INVALID})))
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    t = list(s)
    t[k] = replace(t[k], now=t[k - 3].now)
    add(Vector('T5-now-regress', 'timestamp', 'left', 'C8: now_sec 역행', t,
               Expect({'failed'}, {ORDER, STALE})))
    seq = Seq('left', 0.0, t0=-0.6)
    seq.hold(0.6)
    seq.out = seq.out[:-1]
    seq.t = 0.0
    seq.truth = 90.0
    seq.emit(True)
    add(Vector('T6-prestart-stop', 'timestamp', 'left',
               'C7: started_sec 이전 stamp의 정지 샘플로 시작, 바로 90° 보고', seq.out,
               Expect({'wait_start', 'failed'}, no_turn_cmd=True), started_sec=0.0))
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    t = list(s)
    t[k] = replace(t[k], yaw_stamp=t[k].now + 0.05)
    add(Vector('T7-future-yaw', 'timestamp', 'left', 'yaw stamp가 now보다 미래', t,
               Expect({'failed'}, {ORDER, STALE})))
    for name, over in (('T8-clear-None', {'clear': None}),
                       ('T9-clear-stamp-None', {'clear_stamp': None}),
                       ('T10-stopped-None', {'stopped': None}),
                       ('T11-yaw-None', {'yaw_deg': None})):
        s = nominal('left', 0.0)
        k = next(i for i, x in enumerate(s) if not x.stopped) + 10
        t = list(s)
        t[k] = replace(t[k], **over)
        add(Vector(name, 'timestamp', 'left', f'회전 중 {over}', t,
                   Expect({'failed'}, {AREA, STALE, INVALID})))

    # --- L: 안전 정지 래치 ---------------------------------------------------
    s = nominal('left', 0.0)
    k = next(i for i, x in enumerate(s) if not x.stopped) + 10
    t = list(s)
    t[k] = replace(t[k], clear=False)
    add(Vector('L1-area-then-healthy', 'latch', 'left',
               '회전 중 clear=False 1샘플 후 정상 입력 계속 → 실패 유지', t,
               Expect({'failed'}, {AREA}, latched_after=t[k].now)))
    seq = Seq('right', 0.0)
    seq.hold(0.6)
    seq.turn_to(96)
    seq.turn_to(90)
    seq.hold(0.8)
    add(Vector('L2-overshoot-return', 'latch', 'right', '96°까지 overshoot 후 90°로 복귀',
               seq.out, Expect({'failed'}, {DIRECTION}, latched_after=seq.out[-1].now - 0.8)))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(-5)
    add(Vector('L3-wrong-direction', 'latch', 'left', 'left 요청에 -5° 회전', seq.out,
               Expect({'failed'}, {DIRECTION})))
    seq = Seq('left', 0.0)
    seq.hold(0.6)
    seq.turn_to(90, rate_dps=7.0)    # 12.9s 소요 → 타임아웃 이후 완료 조건 충족
    seq.hold(0.8)
    add(Vector('L4-timeout', 'latch', 'left', '7°/s로 느려 12s 초과 후 정지·정렬', seq.out,
               Expect({'failed'}, {TIMEOUT}, latched_after=12.0)))
    s = nominal('left', 0.0)
    seq = Seq('left', 90.0, t0=round(s[-1].now + DT, 9))
    seq.start = 90.0
    seq.turn_to(20)                    # 완료 후 계속 움직이는 입력
    add(Vector('L5-after-complete', 'latch', 'left', '완료 후 추가 회전 입력 → complete 유지, stop만',
               s + seq.out, Expect({'complete'})))
    return V


# ---------------------------------------------------------------- 불변식·평가
def check_vector(vec: Vector, trace: list[tuple], adapter) -> list[str]:
    """각 관측과 명령·판정 로그를 독립 기준으로 확인한다."""
    errs: list[str] = []
    other = 'right' if vec.direction == 'left' else 'left'
    first_fail = None
    for idx, (smp, cmd, status, cat, prog) in enumerate(trace):
        if cmd not in ('stop', 'left', 'right'):
            errs.append(f'INV1 step{idx}: 명령 {cmd!r}')
        if cmd == other:
            errs.append(f'INV1 step{idx}: 반대 방향 명령')
        if first_fail is not None:
            if status != 'failed' or cmd != 'stop' or cat != first_fail[1]:
                errs.append(f'INV2 step{idx}: 실패 래치 해제 ({status},{cmd},{cat})')
                break
        elif status == 'failed':
            first_fail = (idx, cat)
        if idx and trace[idx - 1][2] == 'complete' and (status != 'complete' or cmd != 'stop'):
            errs.append(f'INV3 step{idx}: complete 이후 {status}/{cmd}')
        if cmd == vec.direction and not _inputs_valid(smp, vec.cfg):
            errs.append(f'INV5 step{idx}: 무효 입력에서 회전 명령')
        if vec.expect.no_turn_cmd and cmd in ('left', 'right'):
            errs.append(f'INV4 step{idx}: 회전 명령 금지 벡터에서 {cmd}')
    if not trace:
        return ['빈 trace']
    _, cmd, status, cat, prog = trace[-1]
    exp = vec.expect
    if status not in exp.status:
        errs.append(f'최종 상태 {status} ∉ {sorted(exp.status)}')
    cats = set(cat) if isinstance(cat, tuple) else {cat}
    if status == 'failed' and exp.reasons and not cats & exp.reasons:
        errs.append(f'실패 범주 {cat} ∉ {sorted(exp.reasons)}')
    if status == 'complete' and exp.progress_deg is not None and (
            prog is None or abs(prog - exp.progress_deg) > vec.cfg['angle_tolerance_deg']):
        errs.append(f'progress {prog}')
    if status == 'complete':
        errs += _completion_witness(vec, trace)
    if exp.latched_after is not None:
        if not any(s.now <= exp.latched_after + 1e-9 and st == 'failed'
                   for s, _, st, _, _ in trace):
            errs.append('래치 시점까지 failed가 아님')
    return errs


def _inputs_valid(s: Sample, cfg: dict) -> bool:
    age = cfg['max_age_sec']

    def fresh(st):
        return st is not None and 0 <= s.now - st <= age + 1e-9
    return (s.yaw_deg is not None and isfinite(s.yaw_deg) and fresh(s.yaw_stamp)
            and s.clear is True and fresh(s.clear_stamp)
            and s.stopped is not None and fresh(s.stopped_stamp))


def _completion_witness(vec: Vector, trace) -> list[str]:
    """INV6: complete 직전 입력만으로 완료 근거가 성립하는지 독립 확인."""
    cfg = vec.cfg
    k = next(i for i, t in enumerate(trace) if t[2] == 'complete')
    s = trace[k][0]
    errs = []
    f = s.frame
    if (f is None or f.camera_id != cfg['required_camera_id']
            or not 0 <= s.now - f.stamp <= cfg['max_age_sec'] + 1e-9):
        errs.append('INV6: 완료 시 지정 카메라의 신선한 프레임 없음')
        return errs
    # 정지 유지: f.stamp 이전 stop_hold_sec 동안 연속 stopped=True(독립 stamp)
    hold_from = f.stamp - cfg['stop_hold_sec']
    win = [t[0] for t in trace[:k + 1] if t[0].stopped_stamp is not None
           and hold_from - 1e-9 <= t[0].stopped_stamp <= f.stamp + 1e-9]
    if not win or any(w.stopped is not True for w in win) or (
            min(w.stopped_stamp for w in win) > hold_from + DT + 1e-9):
        errs.append('INV6: 프레임 이전 정지 유지 구간 미충족')
    seen_before = [t[0].frame.seq for t in trace[:k] if t[0].frame
                   and t[0].frame.camera_id == f.camera_id
                   and t[0].frame.stamp < hold_from]
    if seen_before and f.seq <= max(seen_before):
        errs.append('INV6: 회전 전/중 프레임 재사용')
    return errs
