"""멀티-CCTV 누출 이벤트 중복 억제 및 바닥 범위 통합 테스트."""
from pathlib import Path

import pytest
from solvent.task_manager.forklift_adapter import load_facility_slots
from solvent.task_manager.safety_supervisor import SafetyMode
from solvent.task_manager.task_config import load_task_config
from solvent.task_manager.task_manager_core import TaskManagerCore
from solvent.vision.leak_event_merger import MultiCameraLeakMerger
from solvent.vision.spill_tracker import Box, Detection

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'


def test_staggered_four_cctv_merges_to_single_event():
    """4대 CCTV가 시간차와 위치 오차를 두고 같은 누출을 잡아도 event_id 1개만 발행한다."""
    merger = MultiCameraLeakMerger(merge_distance_m=1.2)

    d1 = merger.register_confirmed(
        ('cctv1', 'floor', 1), 'cv-cctv1-floor-1-5', (4.80, 5.15), (4.65, 5.00, 4.95, 5.30))
    assert d1.is_new_event is True
    assert d1.event_id == 'cv-cctv1-floor-1-5'

    # 작업 중 뒤늦게 다른 CCTV 3대가 최대 ~0.85m 오차로 감지해도 모두 병합
    for cam, xy, box in (
        ('cctv3', (4.95, 5.35), (4.80, 5.20, 5.10, 5.50)),
        ('cctv2', (4.40, 4.85), (4.25, 4.70, 4.55, 5.00)),
        ('cctv4', (5.45, 5.65), (5.30, 5.50, 5.60, 5.80)),
    ):
        dec = merger.register_confirmed((cam, 'floor', 1), f'cv-{cam}-floor-1-10', xy, box)
        assert dec.is_new_event is False
        assert dec.event_id == 'cv-cctv1-floor-1-5'

    assert merger.active_event_ids == ('cv-cctv1-floor-1-5',)


def test_surface_first_then_floor_updates_spill_with_primary_event_id():
    """탱크 표면(4.8, 6.0)이 먼저 확정된 뒤 바닥(4.8, 5.15)이 잡히면 같은 event_id로 바닥 범위를 보낸다."""
    merger = MultiCameraLeakMerger(merge_distance_m=1.2)

    # 1) cctv1 표면 감지 (바닥 bounds 없음, 탱크 중심 좌표)
    d_surf = merger.register_confirmed(
        ('cctv1', 'surface', 1), 'cv-cctv1-surface-1-4', (4.80, 6.00), None)
    assert d_surf.is_new_event is True
    assert merger.due_spills(1.0) == []

    # 2) cctv3 바닥 감지 (거리 0.85 m <= 1.2 m)
    floor_box = (4.65, 5.00, 4.95, 5.30)
    d_floor = merger.register_confirmed(
        ('cctv3', 'floor', 1), 'cv-cctv3-floor-1-6', (4.80, 5.15), floor_box)
    assert d_floor.is_new_event is False
    assert d_floor.event_id == 'cv-cctv1-surface-1-4'
    assert d_floor.distance_m == pytest.approx(0.85, abs=1e-6)

    # 바닥 범위는 대표 event_id 로 발행돼 leak_response_node 가 자동 갱신받을 수 있다
    eid = merger.update_floor_bounds(('cctv3', 'floor', 1), floor_box, 6.0, stamp_msg='s6')
    assert eid == 'cv-cctv1-surface-1-4'
    spills = merger.due_spills(1.0)
    assert len(spills) == 1
    assert spills[0].event_id == 'cv-cctv1-surface-1-4'
    assert spills[0].camera_id == 'cctv3'
    assert spills[0].bounds == floor_box
    assert spills[0].stamp_msg == 's6'


def test_adjacent_tank_leak_is_separate_event():
    """인접 탱크(1.70 m 간격)에서 발생한 진짜 2번째 누출은 별도 event_id로 분리한다."""
    merger = MultiCameraLeakMerger(merge_distance_m=1.2)

    d1 = merger.register_confirmed(
        ('cctv1', 'floor', 1), 'cv-cctv1-floor-1-5', (4.80, 5.15), (4.65, 5.00, 4.95, 5.30))
    d2 = merger.register_confirmed(
        ('cctv2', 'floor', 1), 'cv-cctv2-floor-1-12', (6.50, 5.15), (6.35, 5.00, 6.65, 5.30))

    assert d1.is_new_event is True
    assert d2.is_new_event is True
    assert d2.event_id == 'cv-cctv2-floor-1-12'
    assert len(merger.active_event_ids) == 2


def test_floor_bounds_union_and_occluded_no_republish():
    """여러 CCTV가 동시에 본 바닥 범위는 합집합 1건으로 보내고, 안 보이면 재발행하지 않는다."""
    merger = MultiCameraLeakMerger(merge_distance_m=1.2, floor_union_window_sec=2.0)

    merger.register_confirmed(
        ('cctv1', 'floor', 1), 'cv-cctv1-floor-1-5', (4.80, 5.15), (4.60, 5.00, 4.90, 5.25))
    merger.register_confirmed(
        ('cctv3', 'floor', 1), 'cv-cctv3-floor-1-5', (4.85, 5.20), (4.70, 5.05, 5.05, 5.40))

    merger.update_floor_bounds(('cctv1', 'floor', 1), (4.60, 5.00, 4.90, 5.25), 5.0, 's5a')
    merger.update_floor_bounds(('cctv3', 'floor', 1), (4.70, 5.05, 5.05, 5.40), 5.1, 's5b')

    spills = merger.due_spills(1.0)
    assert len(spills) == 1
    assert spills[0].event_id == 'cv-cctv1-floor-1-5'
    assert spills[0].camera_id == 'cctv1'
    assert spills[0].bounds == (4.60, 5.00, 5.05, 5.40)

    # 다음 주기에 로봇 가림 등으로 어느 카메라도 못 봤으면(update_floor_bounds 미호출) 발행 안 함
    assert merger.due_spills(1.0) == []


def test_clears_only_after_all_cameras_clear_and_allows_redetection():
    """모든 카메라에서 해제된 뒤에만 트랙을 비우고, 이후 재발 누출은 새 event_id로 잡는다."""
    merger = MultiCameraLeakMerger(merge_distance_m=1.2)

    merger.register_confirmed(
        ('cctv1', 'floor', 1), 'cv-cctv1-floor-1-5', (4.80, 5.15), (4.65, 5.00, 4.95, 5.30))
    merger.register_confirmed(
        ('cctv3', 'floor', 1), 'cv-cctv3-floor-1-7', (4.82, 5.18), (4.67, 5.03, 4.97, 5.33))

    # cctv1 만 해제돼도 cctv3 이 남아 있으므로 트랙 유지
    assert merger.sync_camera_sources('cctv1', set()) == []
    assert merger.active_event_ids == ('cv-cctv1-floor-1-5',)

    # cctv3 이 남아 있는 동안 cctv4 가 뒤늦게 감지해도 기존 트랙으로 병합 (중복 방지)
    d4 = merger.register_confirmed(
        ('cctv4', 'floor', 1), 'cv-cctv4-floor-1-10', (4.85, 5.20), (4.70, 5.05, 5.00, 5.35))
    assert d4.is_new_event is False
    assert d4.event_id == 'cv-cctv1-floor-1-5'

    # cctv3, cctv4 모두 해제되면 트랙 제거
    assert merger.sync_camera_sources('cctv3', set()) == []
    assert merger.sync_camera_sources('cctv4', set()) == ['cv-cctv1-floor-1-5']
    assert merger.active_event_ids == ()

    # 이후 같은 자리에서 새로 누출이 터지면 새 event_id 로 정상 감지
    d_new = merger.register_confirmed(
        ('cctv1', 'floor', 2), 'cv-cctv1-floor-2-100', (4.80, 5.15), (4.65, 5.00, 4.95, 5.30))
    assert d_new.is_new_event is True
    assert d_new.event_id == 'cv-cctv1-floor-2-100'


def test_uncalibrated_or_disabled_merger_keeps_independent_events():
    """위치가 없는 카메라나 merge_distance_m=0 설정에서는 함부로 병합하지 않는다."""
    merger = MultiCameraLeakMerger(merge_distance_m=1.2)
    d1 = merger.register_confirmed(('arm', 'floor', 1), 'cv-arm-1', None, None)
    d2 = merger.register_confirmed(('lift_cam', 'floor', 1), 'cv-lift-1', None, None)
    assert d1.is_new_event is True
    assert d2.is_new_event is True

    off = MultiCameraLeakMerger(merge_distance_m=0.0)
    a = off.register_confirmed(('cctv1', 'floor', 1), 'id-1', (4.8, 5.15), None)
    b = off.register_confirmed(('cctv3', 'floor', 1), 'id-2', (4.8, 5.15), None)
    assert a.is_new_event is True
    assert b.is_new_event is True


def test_task_manager_does_not_hold_on_second_cctv_same_leak_but_holds_on_adjacent_tank():
    """실제 TaskManagerCore 연동: 같은 누출의 후속 CCTV는 HOLD가 안 걸리고 옆 탱크는 HOLD가 걸린다."""
    cfg = load_task_config(CONFIG_DIR / 'task_manager.yaml')
    slots = load_facility_slots(CONFIG_DIR / 'facility_slots.yaml')
    core = TaskManagerCore('test-run', cfg, slots, now_sec=1.0, frame_id='map')
    merger = MultiCameraLeakMerger(merge_distance_m=1.2)
    half = 0.3

    def emit_if_new(source_key, raw_id, xy, bounds, now_sec):
        dec = merger.register_confirmed(source_key, raw_id, xy, bounds)
        if not dec.is_new_event:
            return None
        box = Box(xy[0] - half, xy[1] - half, xy[0] + half, xy[1] + half)
        det = Detection(dec.event_id, source_key[0], source_key[1], 'map', now_sec, (box,))
        return core.report_detection(det, now_sec)

    # 1) cctv1 이 North_2 표면 (4.8, 6.0) 감지 → LEAK_RESPONSE 진입
    r1 = emit_if_new(('cctv1', 'surface', 1), 'cv-cctv1-surface-1-5', (4.8, 6.0), None, 5.0)
    assert r1 is not None and r1[0] is True
    assert core.supervisor.mode == SafetyMode.LEAK_RESPONSE

    # 2) 작업 중 cctv3 이 같은 탱크 바닥 (4.8, 5.15) 감지 (거리 0.85m > TM 0.70m)
    #    병합기 덕분에 중복 /leak_event 가 안 나가므로 HOLD 로 멈추지 않고 대응 유지!
    r2 = emit_if_new(
        ('cctv3', 'floor', 1), 'cv-cctv3-floor-1-8',
        (4.8, 5.15), (4.65, 5.00, 4.95, 5.30), 8.0)
    assert r2 is None
    assert core.supervisor.mode == SafetyMode.LEAK_RESPONSE

    # 3) 옆 탱크 North_3 (6.5, 5.15, 거리 1.70m) 에서 진짜 2번째 누출 발생 → 안전하게 HOLD!
    r3 = emit_if_new(
        ('cctv2', 'floor', 1), 'cv-cctv2-floor-1-12',
        (6.5, 5.15), (6.35, 5.00, 6.65, 5.30), 12.0)
    assert r3 is not None and r3[0] is True
    assert core.supervisor.mode == SafetyMode.HOLD
