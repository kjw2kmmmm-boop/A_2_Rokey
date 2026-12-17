"""AI(YOLO11n-seg ONNX) + 시계열(CUSUM + 칼만 필터) 누출 감지 모듈 단위 테스트."""
from pathlib import Path
import zipfile

import cv2
import numpy as np
import pytest
from solvent.vision import leak_timeseries_benchmark as benchmark
from solvent.vision.ibc_defect_receiver_node import choose_split
from solvent.vision.leak_auto_labeler import (
    build_multicam_dataset_and_zip,
    mask_to_yolo_polygons,
)
from solvent.vision.leak_timeseries_cues import CUE_NAMES, LeakCueTracker
from solvent.vision.leak_timeseries_tracker import (
    MultiTankLeakTracker,
    STATE_CONFIRMED_MAXED,
    STATE_CONFIRMED_SPREADING,
    STATE_NORMAL,
    STATE_SUSPECTED,
    TankLeakTimeSeries,
    TimeSeriesParams,
)
from solvent.vision.leak_yolo_segmentor import decode_yolo_seg_outputs, YoloSegParams


def test_normal_noise_no_false_alarm() -> None:
    """정상 미세 잡음만 들어올 때 100스텝 동안 오경보가 없어야 한다."""
    rng = np.random.default_rng(42)
    tracker = TankLeakTimeSeries('tank_A', TimeSeriesParams())
    for i in range(100):
        noisy_area = max(0.0, float(rng.normal(0.0015, 0.0008)))
        st = tracker.update(i * 0.5, noisy_area)
        assert st.state == STATE_NORMAL


def test_weak_leak_cusum_detection_and_eta() -> None:
    """느린 누출에서 SUSPECTED를 거쳐 CONFIRMED_SPREADING과 양수 ETA가 계산되어야 한다."""
    tracker = TankLeakTimeSeries('tank_A', TimeSeriesParams(confirm_hold_sec=4.0))
    saw_suspected = False
    confirmed_status = None

    for i in range(60):
        t_sec = i * 0.5
        area = 0.001 if t_sec < 6.0 else 0.001 + (t_sec - 6.0) * 0.0025
        st = tracker.update(t_sec, area)
        if st.state == STATE_SUSPECTED:
            saw_suspected = True
        if st.state == STATE_CONFIRMED_SPREADING:
            confirmed_status = st

    assert saw_suspected
    assert confirmed_status is not None
    assert confirmed_status.spread_rate_cm2ps > 0.0
    assert confirmed_status.eta_to_max_sec is not None and confirmed_status.eta_to_max_sec > 0.0


def test_strong_leak_reaches_50cm_maxed_and_clamped() -> None:
    """지름 50cm 상한 도달 시 오버슈트 없이 클램프되고 CONFIRMED_MAXED(ETA=0)로 유지되어야 한다."""
    params = TimeSeriesParams(max_diameter_m=0.50)
    max_area = params.max_area_m2()
    tracker = TankLeakTimeSeries('tank_A', params)

    last_st = None
    for i in range(60):
        t_sec = i * 0.5
        area = 0.001 if t_sec < 4.0 else min(max_area * 1.15, (t_sec - 4.0) * 0.02)
        last_st = tracker.update(t_sec, area)
        assert last_st.area_m2 <= max_area + 1e-9

    assert last_st is not None
    assert last_st.state == STATE_CONFIRMED_MAXED
    assert last_st.eta_to_max_sec == 0.0
    assert last_st.diameter_cm <= 50.01


def test_robot_occlusion_holds_alarm() -> None:
    """누출 확정 후 로봇이 가려 측정값 0과 occluded=True가 들어와도 경보와 면적이 유지되어야 한다."""
    tracker = TankLeakTimeSeries('tank_A', TimeSeriesParams(confirm_hold_sec=3.0))
    st = None
    for i in range(30):
        t_sec = i * 0.5
        area = 0.001 if t_sec < 4.0 else 0.01 + (t_sec - 4.0) * 0.005
        st = tracker.update(t_sec, area)

    assert st is not None
    assert st.state in (STATE_CONFIRMED_SPREADING, STATE_CONFIRMED_MAXED)
    area_before = st.area_m2

    for k in range(10):
        occ_st = tracker.update(15.0 + k * 0.5, 0.0, occluded=True)
        assert occ_st.occluded is True
        assert occ_st.state == st.state
        assert abs(occ_st.area_m2 - area_before) < 1e-9


def test_passing_object_filtered_out() -> None:
    """큰 미등록 물체(0.06 m²)가 3초 동안 머물다 사라져도 크기가 안 커지면 오경보가 없어야 한다."""
    tracker = TankLeakTimeSeries(
        'tank_A',
        TimeSeriesParams(
            confirm_hold_sec=5.0, fast_confirm_area_m2=0.045, fast_confirm_sec=1.5
        ),
    )
    for i in range(40):
        t_sec = i * 0.5
        area = 0.06 if (8.0 <= t_sec <= 11.0) else 0.001
        st = tracker.update(t_sec, area)
        assert not st.state.startswith('CONFIRMED')


def test_multi_tank_priority_queue() -> None:
    """다중 탱크 중 MAXED 탱크가 1순위, 그다음 ETA가 짧은 SPREADING 탱크가 2순위여야 한다."""
    multi = MultiTankLeakTracker(['tank_A', 'tank_B'])
    for i in range(40):
        t_sec = i * 0.5
        multi.update_tank('tank_A', t_sec, 0.001 if t_sec < 3 else (t_sec - 3) * 0.004)
        multi.update_tank('tank_B', t_sec, 0.001 if t_sec < 3 else (t_sec - 3) * 0.025)

    queue = multi.get_priority_queue()
    assert len(queue) == 2
    assert queue[0].tank_id == 'tank_B'
    assert queue[0].state == STATE_CONFIRMED_MAXED


def test_decode_yolo_seg_outputs_synthetic_tensor() -> None:
    """YOLO11-seg ONNX 형식 텐서 (1, 37, 100) + (1, 32, 160, 160) 디코딩을 검증한다."""
    det = np.zeros((1, 37, 100), dtype=np.float32)
    proto = np.zeros((1, 32, 160, 160), dtype=np.float32)

    det[0, 0:4, 0] = [320.0, 320.0, 200.0, 200.0]
    det[0, 4, 0] = 0.92
    det[0, 5, 0] = 6.0
    proto[0, 0, 60:100, 60:100] = 1.0

    mask, boxes, max_conf = decode_yolo_seg_outputs(
        det, proto, orig_hw=(480, 640), params=YoloSegParams()
    )
    assert mask.shape == (480, 640)
    assert len(boxes) == 1
    assert abs(max_conf - 0.92) < 1e-5
    assert int(np.count_nonzero(mask)) > 5000


def test_auto_labeler_mask_to_yolo_polygons() -> None:
    """이진 마스크가 0~1 정규화된 YOLO 폴리곤 문자열로 변환되어야 한다."""
    mask = np.zeros((200, 300), dtype=np.uint8)
    cv2.circle(mask, (150, 100), 40, 255, thickness=-1)
    lines = mask_to_yolo_polygons(mask, class_id=0)

    assert len(lines) == 1
    tokens = lines[0].split()
    assert tokens[0] == '0'
    coords = [float(v) for v in tokens[1:]]
    assert len(coords) >= 6 and len(coords) % 2 == 0
    assert all(0.0 <= c <= 1.0 for c in coords)


def test_make_colab_zip_multi_camera_pipeline(tmp_path: Path) -> None:
    """카메라별 reference/leak/normal 폴더로부터 dataset.zip과 미리보기가 생성되어야 한다."""
    raw_root = tmp_path / 'raw_data'
    (raw_root / 'reference').mkdir(parents=True)
    (raw_root / 'leak' / 'nw').mkdir(parents=True)
    (raw_root / 'normal' / 'nw').mkdir(parents=True)

    base = np.full((120, 160, 3), (185, 185, 185), dtype=np.uint8)
    cv2.imwrite(str(raw_root / 'reference' / 'nw.png'), base)

    for idx in range(4):
        leak_img = base.copy()
        cv2.circle(leak_img, (80, 60), 15 + idx * 4, (50, 70, 110), -1)
        cv2.imwrite(str(raw_root / 'leak' / 'nw' / f'nw_{idx:04d}.png'), leak_img)

    robot_img = base.copy()
    cv2.rectangle(robot_img, (20, 20), (90, 90), (20, 40, 200), -1)
    cv2.imwrite(str(raw_root / 'normal' / 'nw' / 'nw_robot.png'), robot_img)

    dataset_dir = tmp_path / 'dataset'
    preview_dir = tmp_path / 'preview'
    zip_path = tmp_path / 'dataset.zip'

    stats = build_multicam_dataset_and_zip(raw_root, dataset_dir, preview_dir, zip_path)
    assert stats['positive_leak'] == 4
    assert stats['negative_empty'] == 1
    assert stats['previews'] == 4
    assert zip_path.is_file()

    norm_labels = list((dataset_dir / 'labels').rglob('norm_*.txt'))
    assert len(norm_labels) == 1
    assert norm_labels[0].read_text(encoding='utf-8') == ''

    with zipfile.ZipFile(zip_path, 'r') as zf:
        assert 'dataset.yaml' in zf.namelist()


def _run_tracker(tracker: TankLeakTimeSeries, area_at, end_sec: float, hidden=(0.0, 0.0)) -> list:
    """2 Hz 로 면적을 넣고 상태를 모은다. hidden 구간은 로봇에 가려진 것으로 넣는다."""
    rng = np.random.default_rng(11)
    result = []
    for step in range(int(end_sec * 2)):
        now = step * 0.5
        occluded = hidden[0] <= now < hidden[1]
        area = max(0.0, area_at(now) + rng.normal(0.0, 0.002))
        result.append(tracker.update(now, None if occluded else area, occluded=occluded))
    return result


def test_lingering_object_needs_check_but_is_not_confirmed() -> None:
    """물체가 15초 머물면 누출로 확정하지 않고, 확인이 필요하다고 알려야 한다."""
    params = TimeSeriesParams()
    history = _run_tracker(
        TankLeakTimeSeries('tank_A', params),
        lambda now: 0.15 if 20.0 <= now < 35.0 else 0.0, 60.0)
    assert not any(s.state in (STATE_CONFIRMED_SPREADING, STATE_CONFIRMED_MAXED) for s in history)
    assert any(s.needs_check for s in history)
    assert not history[-1].needs_check


def test_speed_does_not_jump_after_occlusion() -> None:
    """20초 가려졌다 다시 보여도 표시 속도가 실제(12 cm²/s)의 2배를 넘지 않아야 한다."""
    history = _run_tracker(
        TankLeakTimeSeries('tank_A'),
        lambda now: max(0.0, now - 10.0) * 0.0012, 80.0, hidden=(35.0, 55.0))
    after = [s.spread_rate_cm2ps for s in history if s.timestamp_sec >= 55.0]
    assert 6.0 < min(after) and max(after) < 24.0


def test_global_change_needs_several_tanks_together() -> None:
    """여러 탱크가 동시에 변하면 조명 변화로 알리고, 한 탱크만 변하면 알리지 않는다."""
    for changed, expected in ((4, True), (1, False)):
        tanks = [f'tank_{i}' for i in range(4)]
        multi = MultiTankLeakTracker(tanks)
        seen = False
        for step in range(60):
            for index, tank in enumerate(tanks):
                area = 0.05 if step >= 30 and index < changed else 0.0
                multi.update_tank(tank, step * 0.5, area)
            seen = seen or multi.is_global_change()
        assert seen is expected


def test_defect_split_puts_every_mode_in_val() -> None:
    """불량 종류가 5장 주기로 돌아도 val 에 모든 종류가 같은 비율로 들어가야 한다."""
    modes = ['normal', 'yellowing', 'stain', 'dent', 'combo']
    mode_counts: dict = {}
    val = [modes[i % 5] for i in range(200)
           if choose_split(modes[i % 5], mode_counts, 5) == 'val']
    assert {mode: val.count(mode) for mode in modes} == dict.fromkeys(modes, 8)


def _cue_outcome(name: str, seed: int) -> tuple:
    """가상 시나리오 하나를 여러 단서로 판단한 (확정 지연 s, 확인 요청 여부)."""
    order = (benchmark.LEAKS + benchmark.OTHERS).index(name)
    frames, reference = benchmark.make_frames(name, np.random.default_rng([seed, order]))
    return benchmark.confirm_delay(frames, reference, CUE_NAMES)


def test_cues_confirm_every_kind_of_leak() -> None:
    """단서를 켜도 누출은 모두 확정한다 (놓치는 것이 가장 위험하다)."""
    for name in benchmark.LEAKS:
        assert _cue_outcome(name, 3000)[0] is not None, name


def test_cues_hold_non_leaks_but_still_ask_for_check() -> None:
    """물체·조명은 확정하지 않되, 조용히 버리지 않고 확인을 요청한다."""
    for name in ('parked_object', 'light_drift'):
        delay, asked = _cue_outcome(name, 3000)
        assert delay is None and asked, name
    assert _cue_outcome('slow_vehicle', 3000)[0] is None    # 지나가 버리면 확인 요청은 없어도 된다


def test_cues_survive_robot_occlusion() -> None:
    """로봇이 창 길이보다 오래 가려도 누출을 '한 번에 나타난 물체'로 보지 않는다."""
    tracker, score = LeakCueTracker(), None
    for step in range(80):
        time_sec, hidden = step * 0.5, 10.0 <= step * 0.5 <= 25.0
        mask = np.zeros((120, 160), np.uint8)
        if not hidden:
            cv2.circle(mask, (80, 60), 4 + step // 3, 255, -1)
        score = tracker.update(time_sec, mask, occluded=hidden)
    assert score.score > 0.9, score


def test_cue_names_are_checked() -> None:
    """오타 난 단서 이름은 조용히 무시하지 않는다."""
    with pytest.raises(ValueError):
        LeakCueTracker(enabled=('colour',))
