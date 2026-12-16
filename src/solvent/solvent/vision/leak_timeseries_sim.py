"""
6가지 핵심 시나리오를 합성 영상으로 실행해 시계열(CUSUM + 칼만 필터) 파이프라인을 검증한다.

검증 시나리오:
1. normal          : 정상 바닥 + 카메라 미세 잡음 (오경보 0회 검증)
2. weak_leak       : 느리고 옅은 누출 조기 포착 검증
3. strong_max50    : 지름 50cm 도달 정지 -> CONFIRMED_MAXED 및 상한 클램프 검증
4. early_stopped   : 중간 정지 -> CONFIRMED_STOPPED 및 경보 유지 검증
5. robot_occlusion : 누출 중 로봇 가림 -> 측정 보류(occluded=True) 및 경보 유지 검증
6. passing_object  : 큰 미등록 물체 통과 -> 오경보 0회 검증
"""
import argparse
import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
from solvent.vision.leak_timeseries_tracker import (
    STATE_CONFIRMED_MAXED,
    STATE_CONFIRMED_SPREADING,
    STATE_CONFIRMED_STOPPED,
    TankLeakTimeSeries,
    TimeSeriesParams,
)
from solvent.vision.leak_yolo_segmentor import LabColorFallbackSegmentor, YoloSegParams

IMG_W, IMG_H = 320, 240
METERS_PER_PX = 0.005
DT_SEC = 0.5
TOTAL_STEPS = 80


def make_base_floor() -> np.ndarray:
    """연한 회색 바닥과 중앙 상단 흰색 탱크가 있는 기본 배경 이미지를 생성한다."""
    img = np.full((IMG_H, IMG_W, 3), (182, 184, 184), dtype=np.uint8)
    cv2.rectangle(img, (125, 25), (195, 85), (242, 242, 242), thickness=-1)
    return img


def render_frame(
    base_img: np.ndarray,
    rng: np.random.Generator,
    leak_area_m2: float = 0.0,
    faint: bool = False,
    passing_obj: bool = False,
    robot_occluding: bool = False,
) -> Tuple[np.ndarray, np.ndarray]:
    """주어진 조건에 맞는 카메라 프레임과 로봇 무시 마스크를 합성한다."""
    frame = base_img.astype(np.int16)
    noise = rng.normal(0.0, 4.2, size=frame.shape)
    frame = np.clip(frame + noise, 0, 255).astype(np.uint8)

    if leak_area_m2 > 0.0:
        radius_m = math.sqrt(leak_area_m2 / math.pi)
        radius_px = max(1, int(round(radius_m / METERS_PER_PX)))
        color = (152, 160, 166) if faint else (70, 95, 130)
        cv2.circle(frame, (160, 145), radius_px, color, thickness=-1)

    if passing_obj:
        cv2.rectangle(frame, (130, 120), (185, 165), (90, 100, 110), thickness=-1)

    robot_mask = np.zeros((IMG_H, IMG_W), dtype=np.uint8)
    if robot_occluding:
        cv2.rectangle(frame, (100, 95), (225, 195), (40, 80, 180), thickness=-1)
        cv2.rectangle(robot_mask, (95, 90), (230, 200), 255, thickness=-1)

    return frame, robot_mask


def run_all_scenarios() -> Tuple[Dict[str, dict], List[dict]]:
    """6가지 시나리오를 실행하고 요약 결과와 전체 타임스텝 로그를 반환한다."""
    base_img = make_base_floor()
    seg_params = YoloSegParams(meters_per_pixel=METERS_PER_PX, occlusion_hold_ratio=0.20)
    ts_params = TimeSeriesParams(
        max_diameter_m=0.50,
        confirm_hold_sec=5.0,
        fast_confirm_area_m2=0.045,
        fast_confirm_sec=1.5,
    )
    max_area = ts_params.max_area_m2()

    watch_roi = np.zeros((IMG_H, IMG_W), dtype=np.uint8)
    cv2.circle(watch_roi, (160, 145), 75, 255, thickness=-1)

    scenario_names = [
        'normal',
        'weak_leak',
        'strong_max50',
        'early_stopped',
        'robot_occlusion',
        'passing_object',
    ]
    summaries: Dict[str, dict] = {}
    csv_rows: List[dict] = []

    for seed_idx, name in enumerate(scenario_names):
        rng = np.random.default_rng(100 + seed_idx)
        segmentor = LabColorFallbackSegmentor(
            color_diff_threshold=15.0, min_component_px=12, params=seg_params
        )
        segmentor.set_reference(base_img)
        tracker = TankLeakTimeSeries(tank_id='tank_A', params=ts_params)

        first_suspect_sec = None
        first_confirm_sec = None
        false_confirmed = False
        series_trace: List[dict] = []

        for step in range(TOTAL_STEPS):
            t_sec = round(step * DT_SEC, 2)
            leak_area = 0.0
            faint = False
            passing = False
            occluding = False

            if name == 'weak_leak' and t_sec >= 8.0:
                leak_area = min(max_area, (t_sec - 8.0) * 0.0022)
                faint = True
            elif name == 'strong_max50' and t_sec >= 8.0:
                leak_area = min(max_area, (t_sec - 8.0) * 0.0145)
            elif name == 'early_stopped' and t_sec >= 8.0:
                dt_leak = min(10.0, t_sec - 8.0)
                leak_area = min(max_area, dt_leak * 0.0085)
            elif name == 'robot_occlusion' and t_sec >= 8.0:
                leak_area = min(max_area, (t_sec - 8.0) * 0.0080)
                if 20.0 <= t_sec <= 26.0:
                    occluding = True
            elif name == 'passing_object' and 12.0 <= t_sec <= 15.0:
                passing = True

            frame, robot_mask = render_frame(
                base_img,
                rng,
                leak_area_m2=leak_area,
                faint=faint,
                passing_obj=passing,
                robot_occluding=occluding,
            )
            seg_res = segmentor.predict(
                frame, watch_roi_mask=watch_roi, robot_ignore_mask=robot_mask
            )
            status = tracker.update(
                timestamp_sec=t_sec,
                measured_area_m2=seg_res.area_m2,
                occluded=seg_res.occluded,
            )

            if status.state != 'NORMAL' and first_suspect_sec is None:
                first_suspect_sec = t_sec
            if status.state in (
                STATE_CONFIRMED_SPREADING,
                STATE_CONFIRMED_MAXED,
                STATE_CONFIRMED_STOPPED,
            ):
                if first_confirm_sec is None:
                    first_confirm_sec = t_sec
                if name in ('normal', 'passing_object'):
                    false_confirmed = True

            row = {'scenario': name, **status.to_dict()}
            csv_rows.append(row)
            series_trace.append(
                {
                    't': t_sec,
                    'raw': round(status.raw_area_m2, 4),
                    'kalman': round(status.area_m2, 4),
                    'cusum': round(status.cusum_score, 2),
                    'rate': round(status.spread_rate_cm2ps, 1),
                    'pct': round(status.spread_progress_pct, 1),
                    'eta': status.to_dict()['eta_to_max_sec'],
                    'state': status.state,
                    'occluded': status.occluded,
                }
            )

        final_st = series_trace[-1]
        summaries[name] = {
            'first_suspect_sec': first_suspect_sec,
            'first_confirm_sec': first_confirm_sec,
            'detect_delay_sec': (
                round(first_confirm_sec - 8.0, 2) if first_confirm_sec is not None else None
            ),
            'false_confirmed': false_confirmed,
            'final_state': final_st['state'],
            'final_progress_pct': final_st['pct'],
            'final_rate_cm2ps': final_st['rate'],
            'final_eta_sec': final_st['eta'],
            'trace': series_trace,
        }

    return summaries, csv_rows


def main() -> None:
    """시뮬레이션을 실행하고 결과를 CSV 및 JSON으로 저장한다."""
    parser = argparse.ArgumentParser(description='시계열 누출 감지 6종 시나리오 검증기')
    parser.add_argument(
        '--out-dir',
        default=str(Path.home() / 'ai_leak_dataset' / 'sim_outputs'),
        help='CSV 및 JSON 저장 폴더',
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    summaries, csv_rows = run_all_scenarios()

    csv_path = out_dir / 'timeseries_log.csv'
    with csv_path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(csv_rows[0].keys()))
        writer.writeheader()
        writer.writerows(csv_rows)

    json_path = out_dir / 'simulation_summary.json'
    json_path.write_text(json.dumps(summaries, ensure_ascii=False, indent=2), encoding='utf-8')

    for sc_name, info in summaries.items():
        print(
            f"- {sc_name:16s} | 상태={info['final_state']:20s} "
            f"| 의심={str(info['first_suspect_sec']):5s}s "
            f"| 확정={str(info['first_confirm_sec']):5s}s "
            f"| 진행률={info['final_progress_pct']:5.1f}% "
            f"| 오경보={info['false_confirmed']}"
        )


if __name__ == '__main__':
    main()
