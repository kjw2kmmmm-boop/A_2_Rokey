"""leak_color_detector 순수 로직 테스트 (ROS 없이 합성 이미지로)."""
import math

import cv2
import numpy as np
import pytest

from solvent.vision.leak_color_detector import (
    floor_point_from_pixel, LeakColorDetector, LeakDetectorParams, mask_bounding_box,
    project_points, Region, region_in_frame, robot_ignore_mask, STATE_CANDIDATE, STATE_LEAK,
    STATE_OK, STATE_WARMING, tank_area_mask, tank_surface_labels,
)

W, H = 640, 360
FLOOR_BGR = (150, 152, 155)
TANK_BGR = (235, 238, 240)
LEAK_BGR = (20, 60, 120)      # 갈색 액체
ROBOT_BGR = (30, 90, 230)     # 주황 지게차
# 씬의 CCTV_SW (config/leak_detector.yaml 의 cctv3 와 같은 값)
CCTV3_CALIBRATION = {
    'position_m': (0.28, 0.28, 3.9),
    'orientation_wxyz': (0.8226474, 0.3363462, -0.1734774, -0.4242972),
    'focal_length_mm': 18.0, 'horizontal_aperture_mm': 36.0,
}


def scene(leak=None, robot=None, yellow_line=False) -> np.ndarray:
    """회색 바닥 + 흰 탱크 1개. leak/robot = (x, y) 중심 px."""
    img = np.full((H, W, 3), FLOOR_BGR, np.uint8)
    cv2.rectangle(img, (260, 100), (380, 220), TANK_BGR, -1)
    if yellow_line:
        cv2.line(img, (240, 240), (400, 240), (40, 200, 230), 4)
    if leak:
        cv2.ellipse(img, leak, (30, 12), 0, 0, 360, LEAK_BGR, -1)
    if robot:
        x, y = robot
        cv2.rectangle(img, (x - 20, y - 20), (x + 20, y + 20), ROBOT_BGR, -1)
    return img


def run(det, frames, dt=0.5, t0=0.0):
    result = None
    for i, img in enumerate(frames):
        result = det.update(img, t0 + i * dt)
    return result


def static_detector(**kw) -> LeakColorDetector:
    params = LeakDetectorParams(mode='static', warmup_frames=4, confirm_sec=3.0, **kw)
    return LeakColorDetector(params)


def test_warmup_then_ok():
    det = static_detector()
    assert det.update(scene(), 0.0)[0] == STATE_WARMING
    state, regions = run(det, [scene()] * 6, t0=0.5)
    assert state == STATE_OK and regions == []


def test_leak_next_to_tank_is_confirmed_after_confirm_sec():
    det = static_detector()
    run(det, [scene()] * 4)
    state, regions = det.update(scene(leak=(320, 240)), 2.0)
    assert state == STATE_CANDIDATE and len(regions) == 1
    state, regions = run(det, [scene(leak=(320, 240))] * 8, t0=2.5)
    assert state == STATE_LEAK
    r = regions[0]
    assert r.confirmed and r.first_seen_sec == pytest.approx(2.0)
    cx, cy = r.center()
    assert cx == pytest.approx(320 / W, abs=0.03) and cy == pytest.approx(240 / H, abs=0.05)


def test_passing_robot_is_not_confirmed():
    det = static_detector()
    run(det, [scene()] * 4)
    frames = [scene(robot=(200 + 30 * i, 240)) for i in range(10)]   # 매 프레임 자리가 바뀐다
    state, _ = run(det, frames, t0=2.0)
    assert state != STATE_LEAK


def test_color_far_from_tank_is_ignored():
    det = static_detector()
    run(det, [scene()] * 4)
    state, regions = run(det, [scene(leak=(80, 320))] * 10, t0=2.0)
    assert state == STATE_OK and regions == []


def test_yellow_floor_line_is_ignored():
    det = static_detector()
    run(det, [scene()] * 4)
    state, _ = run(det, [scene(yellow_line=True)] * 10, t0=2.0)
    assert state == STATE_OK


def test_confirmed_leak_stays_when_hidden():
    det = static_detector()
    run(det, [scene()] * 4)
    run(det, [scene(leak=(320, 240))] * 10, t0=2.0)
    state, _ = run(det, [scene()] * 6, t0=10.0)   # 로봇이 가리거나 화면에서 안 보여도
    assert state == STATE_LEAK


def shadowed(img: np.ndarray) -> np.ndarray:
    """탱크 아래 그림자 (탱크를 들어 옮기면 사라진다)."""
    cv2.ellipse(img, (320, 240), (40, 14), 0, 0, 360, (90, 92, 95), -1)
    return img


def test_removed_tank_shadow_is_reported_without_forget():
    det = static_detector()
    run(det, [shadowed(scene())] * 4)
    state, _ = run(det, [scene()] * 10, t0=2.0)
    assert state == STATE_LEAK       # 바뀐 바닥을 누출로 본다 (forget_mask 가 필요한 이유)


def test_forget_mask_relearns_slot_after_tank_leaves():
    det = static_detector()
    run(det, [shadowed(scene())] * 4)
    slot = np.zeros((H, W), np.uint8)
    cv2.circle(slot, (320, 240), 70, 255, -1)
    for i in range(3):               # 지게차가 칸에서 탱크를 드는 동안: 가리고 배경을 잊는다
        det.update(scene(), 2.0 + i * 0.5, ignore_mask=slot, forget_mask=slot)
    state, regions = run(det, [scene()] * 10, t0=4.0)
    assert state == STATE_OK and regions == []


def test_forget_mask_does_not_hide_leak_outside_slot():
    det = static_detector()
    run(det, [scene()] * 4)
    slot = np.zeros((H, W), np.uint8)
    cv2.circle(slot, (200, 240), 30, 255, -1)
    det.update(scene(), 2.0, ignore_mask=slot, forget_mask=slot)
    state, _ = run(det, [scene(leak=(340, 240))] * 10, t0=2.5)
    assert state == STATE_LEAK


def test_moving_camera_needs_colorful_pixels_near_tank():
    det = LeakColorDetector(LeakDetectorParams(mode='moving', confirm_sec=1.0))
    assert det.update(scene(), 0.0)[0] == STATE_OK
    state, _ = run(det, [scene(leak=(320, 240))] * 4, t0=1.0)
    assert state == STATE_LEAK


def test_invalid_params_rejected():
    with pytest.raises(ValueError):
        LeakColorDetector(LeakDetectorParams(mode='spin'))
    with pytest.raises(ValueError):
        LeakColorDetector(LeakDetectorParams(confirm_sec=0))


def test_floor_point_straight_down():
    # 높이 4 m 에서 바로 아래를 보는 카메라 (회전 없음 = -Z 방향, 즉 아래)
    p = floor_point_from_pixel(0.5, 0.5, 640, 360, (3.0, 2.0, 4.0), (1, 0, 0, 0), 18.0, 36.0)
    assert p == pytest.approx((3.0, 2.0))


def test_floor_point_none_when_looking_up():
    # x 축으로 180° 돌리면 위(+Z)를 본다
    q = (math.cos(math.pi / 2), math.sin(math.pi / 2), 0, 0)
    assert floor_point_from_pixel(0.5, 0.5, 640, 360, (0, 0, 4.0), q, 18.0, 36.0) is None


def test_parked_robot_is_confirmed_without_mask_but_ignored_with_mask():
    frames = [scene(robot=(320, 245))] * 10   # 지게차가 탱크 바로 앞에 서 있다
    det = static_detector()
    run(det, [scene()] * 4)
    assert run(det, frames, t0=2.0)[0] == STATE_LEAK      # 마스크 없으면 오탐
    mask = np.zeros((H, W), np.uint8)
    cv2.rectangle(mask, (290, 215), (350, 275), 255, -1)
    det = static_detector()
    run(det, [scene()] * 4)
    state = None
    for i, img in enumerate(frames):
        state, _ = det.update(img, 2.0 + i * 0.5, ignore_mask=mask)
    assert state == STATE_OK


def test_projection_matches_floor_point():
    calib = CCTV3_CALIBRATION
    floor = floor_point_from_pixel(0.4, 0.7, 640, 360, **calib)
    px = project_points(np.array([[floor[0], floor[1], 0.0]]), 640, 360, **calib)[0]
    assert px == pytest.approx((0.4 * 640, 0.7 * 360), abs=0.01)


def test_robot_mask_covers_projected_robot():
    calib = CCTV3_CALIBRATION
    mask = robot_ignore_mask(640, 360, [(3.0, 2.0, 0.5, 1.2)], calib)
    u, v = project_points(np.array([[3.0, 2.0, 0.0]]), 640, 360, **calib)[0]
    assert mask[int(v), int(u)] == 255
    assert 0 < (mask > 0).mean() < 0.5


def test_tank_area_mask_is_floor_ring_without_tank_body():
    mask = tank_area_mask(640, 360, [(3.1, 2.0, 1.2, 1.0)], CCTV3_CALIBRATION, 1.0, 1.27)
    point = lambda x, y, z=0.0: project_points(np.array([[x, y, z]]), 640, 360,  # noqa: E731
                                               **CCTV3_CALIBRATION)[0].astype(int)
    u, v = point(3.1, 1.0)         # 탱크 자리 앞 바닥 (자리 끝에서 0.5 m)
    assert mask[v, u] == 255
    u, v = point(3.1, 2.0, 1.27)   # 탱크 윗면 = 몸통
    assert mask[v, u] == 0


def test_watch_area_limits_static_detection():
    det = static_detector()
    area = np.zeros((H, W), np.uint8)
    cv2.rectangle(area, (240, 225), (400, 300), 255, -1)   # 탱크 앞 바닥만
    det.set_watch_area(area)
    run(det, [scene()] * 4)
    assert run(det, [scene(leak=(80, 320))] * 10, t0=2.0)[0] == STATE_OK      # 감시 영역 밖
    det.reset()
    run(det, [scene()] * 4)
    assert run(det, [scene(leak=(320, 255))] * 10, t0=2.0)[0] == STATE_LEAK   # 감시 영역 안


def test_dark_brown_leak_in_yellow_hue_range_is_detected():
    brown = (25, 75, 110)   # H ≈ 16 (노란 바닥선과 같은 색조), 어두움
    det = static_detector()
    run(det, [scene()] * 4)
    frames = []
    for _ in range(10):
        img = scene()
        cv2.ellipse(img, (320, 240), (30, 12), 0, 0, 360, brown, -1)
        frames.append(img)
    assert run(det, frames, t0=2.0)[0] == STATE_LEAK


def test_full_frame_watch_without_tank_detects_new_color_only():
    """탱크·로봇이 없는 씬: 처음 5프레임을 기준으로 화면 전체에서 색이 바뀐 곳을 잡는다."""
    rng = np.random.default_rng(0)

    def empty_floor(leak=None) -> np.ndarray:
        img = np.full((H, W, 3), FLOOR_BGR, np.int16)
        img += rng.integers(-4, 5, img.shape, dtype=np.int16)   # 렌더링 잡음
        img = img.clip(0, 255).astype(np.uint8)
        if leak:
            cv2.ellipse(img, leak, (30, 12), 0, 0, 360, LEAK_BGR, -1)
        return img

    det = LeakColorDetector(LeakDetectorParams(mode='static', warmup_frames=5, confirm_sec=3.0))
    det.set_watch_area(np.full((H, W), 255, np.uint8))
    state, _ = run(det, [empty_floor() for _ in range(12)])
    assert state == STATE_OK                       # 잡음만으로는 아무것도 안 잡힌다
    state, regions = run(det, [empty_floor(leak=(80, 320)) for _ in range(10)], t0=6.0)
    assert state == STATE_LEAK and len(regions) == 1   # 탱크와 먼 곳이어도 잡는다


def test_confirmed_leak_clears_after_gone_when_enabled():
    """confirmed_clear_sec > 0: 누출이 치워지고 그 시간 동안 안 보이면 다시 ok."""
    det = static_detector(confirmed_clear_sec=2.0)
    run(det, [scene()] * 4)
    state, _ = run(det, [scene(leak=(320, 240))] * 8, t0=2.0)
    assert state == STATE_LEAK
    state, _ = det.update(scene(), 6.5)            # 방금 치움: 아직 유지
    assert state == STATE_LEAK
    state, regions = run(det, [scene()] * 6, t0=7.0)
    assert state == STATE_OK and regions == []


def _pixel(x, y, z, width=640, height=360):
    u, v = project_points(np.array([[x, y, z]]), width, height, **CCTV3_CALIBRATION)[0]
    return int(u), int(v)


def test_tank_surface_labels_mark_each_tank_body():
    areas = [(3.1, 2.0, 1.2, 1.0), (5.5, 2.0, 1.2, 1.0)]
    labels = tank_surface_labels(640, 360, areas, CCTV3_CALIBRATION, 1.27)
    u, v = _pixel(3.1, 2.0, 1.27)
    assert labels[v, u] == 1
    u, v = _pixel(5.5, 2.0, 0.6)
    assert labels[v, u] == 2
    u, v = _pixel(3.1, 0.5, 0.0)       # 탱크 앞 바닥
    assert labels[v, u] == 0


def test_tank_surface_labels_nearer_tank_wins_when_overlapping():
    # 카메라(0.28, 0.28)에서 같은 방향으로 겹쳐 보이는 두 탱크: 가까운 쪽(1번)이 앞
    areas = [(2.0, 2.0, 1.2, 1.0), (3.5, 3.5, 1.2, 1.0)]
    labels = tank_surface_labels(640, 360, areas, CCTV3_CALIBRATION, 1.27)
    u, v = _pixel(2.0, 2.0, 1.0)
    assert labels[v, u] == 1


def test_mask_bounding_box_pads_and_clips():
    mask = np.zeros((100, 200), np.uint8)
    assert mask_bounding_box(mask) is None
    mask[10:20, 5:30] = 1
    assert mask_bounding_box(mask) == (5, 10, 30, 20)
    assert mask_bounding_box(mask, pad_px=8) == (0, 2, 38, 28)


def test_region_in_frame_converts_crop_ratio_to_frame_ratio():
    region = Region(region_id=3, bbox=(0.5, 0.5, 0.25, 0.5), contour=[(0.5, 0.5), (1.0, 1.0)],
                    area_ratio=0.1, first_seen_sec=1.0, last_seen_sec=2.0, confirmed=True,
                    anchor=(0.5, 0.5))
    out = region_in_frame(region, (100, 50, 300, 150), 400, 200)   # 200x100 px 잘라냄
    assert out.bbox == pytest.approx((0.5, 0.5, 0.125, 0.25))
    assert out.contour == [pytest.approx((0.5, 0.5)), pytest.approx((0.75, 0.75))]
    assert out.area_ratio == pytest.approx(0.1 * 200 * 100 / (400 * 200))
    assert out.anchor == pytest.approx((0.5, 0.5))
    assert (out.region_id, out.confirmed, out.first_seen_sec) == (3, True, 1.0)


def test_thin_streak_on_tank_wall_found_in_high_res_crop():
    """1920 화면의 탱크 벽에 폭 4 px 갈색 줄(크랙 누출) → 잘라서 원본 해상도로 보면 확정된다."""
    width, height = 1920, 1080
    areas = [(3.1, 2.0, 1.2, 1.0)]
    labels = tank_surface_labels(width, height, areas, CCTV3_CALIBRATION, 1.27)
    x0, y0, x1, y1 = mask_bounding_box(labels > 0, 12)
    frame = np.full((height, width, 3), FLOOR_BGR, np.uint8)
    frame[labels > 0] = TANK_BGR
    leaking = frame.copy()
    top, bottom = _pixel(3.1, 1.5, 1.0, width, height), _pixel(3.1, 1.5, 0.3, width, height)
    cv2.line(leaking, top, bottom, LEAK_BGR, 4)

    params = LeakDetectorParams(mode='static', warmup_frames=4, confirm_sec=2.0,
                                min_region_px=30, color_diff_threshold=25.0,
                                working_width_px=min(x1 - x0, 1920))
    det = LeakColorDetector(params)
    det.set_watch_area(((labels[y0:y1, x0:x1] > 0) * 255).astype(np.uint8))
    crop = (slice(y0, y1), slice(x0, x1))
    run(det, [frame[crop]] * 4)
    state, regions = run(det, [leaking[crop]] * 8, t0=2.0)
    assert state == STATE_LEAK
    full = region_in_frame(regions[0], (x0, y0, x1, y1), width, height)
    u, v = full.floor_center()
    assert labels[int(v * height), int(u * width)] == 1

    # 같은 줄을 640 폭 화면 전체로 줄여 보면 너무 가늘어서 못 잡는다 (바닥 감지기 기본 설정)
    small = LeakColorDetector(LeakDetectorParams(mode='static', warmup_frames=4, confirm_sec=2.0))
    run(small, [frame] * 4)
    assert run(small, [leaking] * 8, t0=2.0)[0] != STATE_LEAK


def test_confirmed_leak_kept_while_occluded_by_ignore_mask():
    """confirmed_clear_sec > 0 이어도 로봇 ignore_mask 가 가리는 동안은 경보가 꺼지지 않는다."""
    det = static_detector(confirmed_clear_sec=2.0)
    run(det, [scene()] * 4)
    state, regions = run(det, [scene(leak=(320, 240))] * 8, t0=2.0)
    assert state == STATE_LEAK
    last_visible = regions[0].last_seen_sec

    # 로봇이 누출 위를 4초(confirmed_clear_sec 2초 초과) 동안 가린다
    occ_mask = np.zeros((H, W), np.uint8)
    cv2.rectangle(occ_mask, (280, 215), (360, 265), 255, -1)
    for i in range(9):
        state, regions = det.update(scene(robot=(320, 240)), 6.0 + i * 0.5, ignore_mask=occ_mask)
        assert state == STATE_LEAK
        # 가려진 동안 실제로 본 시각(last_seen_sec)은 바뀌지 않아야 한다 (옛 범위 재발행 방지)
        assert regions[0].last_seen_sec == pytest.approx(last_visible)

    # 로봇이 비켜났는데 누출이 실제로 치워졌으면 그때부터 confirmed_clear_sec 뒤에 해제
    state, regions = run(det, [scene()] * 6, t0=10.5)
    assert state == STATE_OK and regions == []


def test_candidate_not_forgotten_while_occluded_by_ignore_mask():
    """확정 전 후보가 로봇 ignore_mask 에 forget_sec 이상 가려져도 리셋되지 않는다."""
    det = static_detector(forget_sec=1.0)
    run(det, [scene()] * 4)
    assert det.update(scene(leak=(320, 240)), 2.0)[0] == STATE_CANDIDATE
    occ_mask = np.zeros((H, W), np.uint8)
    cv2.rectangle(occ_mask, (280, 215), (360, 265), 255, -1)
    for i in range(4):
        state, _ = det.update(scene(robot=(320, 240)), 2.5 + i * 0.5, ignore_mask=occ_mask)
        assert state == STATE_CANDIDATE
    # 로봇이 지나간 직후 다시 보이면 처음 시각(2.0s) 기준으로 3초 지나 바로 확정
    state, _ = det.update(scene(leak=(320, 240)), 5.0)
    assert state == STATE_LEAK


def test_blur_kernel_validation_and_small_blur():
    """blur_kernel_px 는 0 또는 양의 홀수만 허용하며 3 에서도 정상 동작한다."""
    with pytest.raises(ValueError):
        LeakDetectorParams(blur_kernel_px=4).validate()
    with pytest.raises(ValueError):
        LeakDetectorParams(blur_kernel_px=-1).validate()
    params = LeakDetectorParams(mode='static', warmup_frames=4, confirm_sec=1.5, blur_kernel_px=3)
    det = LeakColorDetector(params)
    run(det, [scene()] * 4)
    state, _ = run(det, [scene(leak=(320, 240))] * 5, t0=2.0)
    assert state == STATE_LEAK
