"""
면적만 볼 때와 여러 단서를 함께 볼 때의 누출 확정 성능을 가상 시나리오로 비교한다.

YOLO 는 이미 있다고 보고, 실제 모양에 YOLO 같은 오차(경계 흔들림·가끔 놓침·작은 오검출)를 넣은 마스크를 만든다.
Isaac·ROS·YOLO 모델 없이 돈다. 가상 자료의 점수이므로 실제 CCTV 성능으로 쓰면 안 된다.

실행: cd src/solvent && python3 -m solvent.vision.leak_timeseries_benchmark --runs 100
임계값을 고칠 때는 --first-seed 1000 처럼 다른 난수로 맞추고, 보고에는 기본값(0)의 결과를 쓴다.
"""
import argparse
from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
from solvent.vision.leak_timeseries_cues import CUE_NAMES, LeakCueTracker
from solvent.vision.leak_timeseries_tracker import TankLeakTimeSeries

WIDTH_PX, HEIGHT_PX = 160, 120
METERS_PER_PX = 0.01
STEP_SEC = 0.5
START_SEC = 8.0                 # 이 전에는 정상 바닥
END_SEC = 60.0
DROPOUT_RATIO = 0.08            # YOLO 가 한 프레임을 통째로 놓치는 비율

LEAKS = ('weak', 'medium', 'strong', 'one_way_flow', 'leak_then_person', 'leak_in_light_drift')
OTHERS = ('normal', 'person', 'slow_vehicle', 'entering_object', 'parked_object',
          'light_drift', 'moving_shadow')
SCENARIO_KO = {
    'weak': '약한 누출', 'medium': '중간 누출', 'strong': '강한 누출',
    'one_way_flow': '한쪽으로 흐르는 누출', 'leak_then_person': '누출 중 사람이 지나감',
    'leak_in_light_drift': '조명이 변하는 중의 누출', 'normal': '정상 바닥',
    'person': '지나가는 사람', 'slow_vehicle': '천천히 지나가는 차량',
    'entering_object': '화면으로 들어와 멈추는 물체', 'parked_object': '놓고 간 물체',
    'light_drift': '서서히 변하는 조명', 'moving_shadow': '움직이는 그림자'}


@dataclass
class Frame:
    """한 시점의 가상 입력."""

    time_sec: float
    mask: np.ndarray
    image: np.ndarray


def _ellipse(center: Tuple[float, float], axes: Tuple[float, float], angle: float,
             waves: Optional[np.ndarray] = None) -> np.ndarray:
    """가장자리가 waves 만큼 들쭉날쭉한 타원 마스크."""
    turn = np.linspace(0.0, 2.0 * math.pi, 48, endpoint=False)
    reach = np.ones_like(turn)
    for order, phase in enumerate(() if waves is None else waves, start=2):
        reach += 0.10 * np.sin(order * turn + phase)
    x, y = axes[0] * reach * np.cos(turn), axes[1] * reach * np.sin(turn)
    points = np.stack([center[0] + x * math.cos(angle) - y * math.sin(angle),
                       center[1] + x * math.sin(angle) + y * math.cos(angle)], axis=1)
    mask = np.zeros((HEIGHT_PX, WIDTH_PX), np.uint8)
    cv2.fillPoly(mask, [np.round(points).astype(np.int32)], 255)
    return mask


def _box(center: Tuple[float, float], size: Tuple[float, float]) -> np.ndarray:
    mask = np.zeros((HEIGHT_PX, WIDTH_PX), np.uint8)
    low = (int(center[0] - size[0] / 2), int(center[1] - size[1] / 2))
    high = (int(center[0] + size[0] / 2), int(center[1] + size[1] / 2))
    cv2.rectangle(mask, low, high, 255, thickness=-1)
    return mask


def _yolo_like(mask: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """YOLO-seg 처럼 경계가 1~2 px 흔들리고, 가끔 놓치고, 가끔 작은 오검출이 생긴 마스크."""
    if rng.random() < DROPOUT_RATIO:
        return np.zeros_like(mask)
    noise = cv2.GaussianBlur(rng.normal(0.0, 1.0, mask.shape).astype(np.float32), (0, 0), 3.0)
    noise *= 0.12 / max(1e-6, float(noise.std()))
    soft = cv2.GaussianBlur(mask.astype(np.float32) / 255.0, (0, 0), 1.5)
    result = ((soft + noise * (soft > 0.02) * (soft < 0.98)) > rng.uniform(0.42, 0.58))
    result = result.astype(np.uint8) * 255
    if rng.random() < 0.05:
        spot = (int(rng.integers(5, WIDTH_PX - 5)), int(rng.integers(5, HEIGHT_PX - 5)))
        cv2.circle(result, spot, int(rng.integers(1, 4)), 255, thickness=-1)
    return result


def make_frames(name: str, rng: np.random.Generator) -> Tuple[List[Frame], np.ndarray]:
    """시나리오 하나의 (프레임들, 정상 바닥 사진). 크기·속도·색·위치는 매번 무작위다."""
    reference = np.full((HEIGHT_PX, WIDTH_PX, 3), rng.uniform(140, 190), np.float32)
    reference += rng.normal(0.0, 3.0, 3)
    center = np.array([rng.uniform(60, 100), rng.uniform(50, 75)])
    waves, angle = rng.uniform(0.0, 6.3, 3), float(rng.uniform(0.0, math.pi))
    stretch = float(rng.uniform(1.0, 1.5))
    liquid = reference[0, 0] * rng.uniform(0.15, 0.75)
    item = rng.uniform(30, 230, 3)
    heading = float(rng.choice([-1.0, 1.0]))
    size = (float(rng.uniform(25, 50)), float(rng.uniform(25, 50)))
    rate_m2ps = {'weak': rng.uniform(0.0006, 0.0015), 'strong': rng.uniform(0.006, 0.015)}.get(
        name, rng.uniform(0.0015, 0.005))
    walk_px = STEP_SEC * rng.uniform(0.5, 1.2) / METERS_PER_PX
    creep_px = STEP_SEC * rng.uniform(0.04, 0.12) / METERS_PER_PX
    pass_start = START_SEC + float(rng.uniform(2.0, 8.0))
    drift_per_sec = float(rng.uniform(0.6, 1.6)) * heading
    stop_px = float(rng.uniform(0.35, 0.6)) * WIDTH_PX
    texture = cv2.GaussianBlur(rng.normal(0.0, 1.0, (HEIGHT_PX, WIDTH_PX)).astype(np.float32),
                               (0, 0), 12.0)
    texture /= float(np.abs(texture).max())
    max_area_m2 = math.pi * 0.25 ** 2

    frames = []
    for step in range(int(END_SEC / STEP_SEC)):
        time_sec = step * STEP_SEC
        since, image = max(0.0, time_sec - START_SEC), reference.copy()
        mask = np.zeros((HEIGHT_PX, WIDTH_PX), np.uint8)

        if name in ('light_drift', 'leak_in_light_drift'):
            shift = float(np.clip(drift_per_sec * since, -45.0, 45.0))
            image += shift * (1.0 + 0.5 * texture)[..., None]
            if name == 'light_drift':                      # 많이 변한 곳부터 액체로 착각한다
                mask[np.abs(shift) * (1.0 + 0.5 * texture) > 14.0] = 255

        if name in LEAKS and since > 0.0:
            radius = math.sqrt(min(max_area_m2, rate_m2ps * since) / math.pi) / METERS_PER_PX
            if name == 'one_way_flow':
                axes = (radius * 1.5, radius / 1.5)
                spot = center + 0.8 * axes[0] * np.array([math.cos(angle), math.sin(angle)])
            else:
                axes, spot = (radius * math.sqrt(stretch), radius / math.sqrt(stretch)), center
            leak = _ellipse(tuple(spot), axes, angle, waves)
            image[leak > 0] += liquid - reference[0, 0]
            mask |= leak

        passed = (time_sec - pass_start) / STEP_SEC
        body = None
        if name in ('person', 'leak_then_person') and passed >= 0.0:
            body = _box((-20.0 + walk_px * passed, center[1]), (size[0] * 0.6, size[1]))
        elif name == 'slow_vehicle':
            body = _box((-30.0 + creep_px * max(0.0, passed), center[1]), size)
        elif name == 'entering_object':
            body = _box((min(stop_px, -30.0 + creep_px * max(0.0, passed)), center[1]), size)
        elif name == 'parked_object' and passed >= 0.0:
            body = _box(tuple(center), size)
        elif name == 'moving_shadow':
            spot = (-30.0 + 0.5 * creep_px * max(0.0, passed), center[1])
            body = _ellipse(spot, (size[0] * 0.7, size[1] * 0.5), angle)
        if body is not None:
            color = reference[0, 0] * 0.6 if name == 'moving_shadow' else item
            image[body > 0] = color
            mask = mask & ~body if name == 'leak_then_person' else mask | body

        noisy = np.clip(image + rng.normal(0.0, 4.0, image.shape), 0, 255).astype(np.uint8)
        frames.append(Frame(time_sec, _yolo_like(mask, rng), noisy))
    return frames, np.clip(reference, 0, 255).astype(np.uint8)


def confirm_delay(frames: List[Frame], reference: np.ndarray,
                  cues: Optional[Tuple[str, ...]]) -> Tuple[Optional[float], bool]:
    """(누출로 확정한 시각 - START_SEC, 확인 요청이 한 번이라도 났는지). cues=None 이면 면적만 본다."""
    tracker = TankLeakTimeSeries('tank')
    cue_tracker = None if cues is None else LeakCueTracker(enabled=cues)
    asked = False
    for frame in frames:
        score = None
        if cue_tracker is not None:
            score = cue_tracker.update(frame.time_sec, frame.mask, frame.image, reference).score
        area_m2 = np.count_nonzero(frame.mask) * METERS_PER_PX ** 2
        asked |= tracker.update(frame.time_sec, area_m2, cue_score=score).needs_check
        if tracker.confirmed:
            return frame.time_sec - START_SEC, asked
    return None, asked


def run(runs: int, first_seed: int, ablation: bool) -> Dict[str, Dict[str, list]]:
    """{방법: {시나리오: [(확정 시각, 확인 요청) ...]}}."""
    methods: Dict[str, Optional[Tuple[str, ...]]] = {'면적만': None, '여러 단서': CUE_NAMES}
    if ablation:
        for name in CUE_NAMES:
            methods[f'{name} 빼기'] = tuple(c for c in CUE_NAMES if c != name)
    results = {method: {name: [] for name in LEAKS + OTHERS} for method in methods}
    for number, name in enumerate(LEAKS + OTHERS):
        for i in range(runs):
            frames, reference = make_frames(
                name, np.random.default_rng([first_seed + i, number]))
            for method, cues in methods.items():
                results[method][name].append(confirm_delay(frames, reference, cues))
    return results


def main() -> None:
    """비교표를 찍는다."""
    parser = argparse.ArgumentParser(description='누출 시계열 판단 비교 (가상 자료)')
    parser.add_argument('--runs', type=int, default=100)
    parser.add_argument('--first-seed', type=int, default=0)
    parser.add_argument('--ablation', action='store_true', help='단서를 하나씩 빼고도 비교한다')
    args = parser.parse_args()
    for method, scenarios in run(args.runs, args.first_seed, args.ablation).items():
        print(f'\n== {method}')
        for name, outcomes in scenarios.items():
            delays = [delay for delay, _ in outcomes if delay is not None]
            asked = sum(delay is None and ask for delay, ask in outcomes)
            middle = f'{np.median(delays):5.1f}초' if delays else '   - '
            worst = f'{np.percentile(delays, 95):5.1f}초' if delays else '   - '
            kind = '확정' if name in LEAKS else '오확정'
            print(f'{kind} {len(delays):3d}/{args.runs} 중앙 {middle} 95% {worst} '
                  f'확인요청만 {asked:3d} | {SCENARIO_KO[name]}')


if __name__ == '__main__':
    main()
