"""손목 카메라(Camera_OmniVision_OV9782_Color) CV 기반 원형 오염물 세그먼트 검출·중앙 정렬,
3·5축 90도 기준 Ridgeback 제자리 회전 + 직진/후진 정렬 및 실시간 뷰어 모듈.
(오염물 스폰 로직 미포함)
"""
import asyncio
import builtins
import math
import sys
import traceback
from typing import Optional, Tuple

import numpy as np
import omni.kit.app
import omni.physics.tensors as physics_tensors
import omni.replicator.core as rep
import omni.timeline
import omni.ui as ui
import omni.usd
from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

CAM_RES = (320, 200)
ROI_BOTTOM_RATIO = 0.68    # 하단 그리퍼/반사 영역 제외 비율 (상단 68% 사용)
MIN_SPILL_PIXELS = 25

CENTER_TOLERANCE_PX = 5.0  # 십자선 일치 정지 허용 오차 (px)
YAW_ALIGN_PX = 7.0         # 이 오차 초과 시 제자리 회전만 먼저 수행 (px)

HOME_DEG = [0.0, 0.0, -90.0, 0.0, -90.0, 90.0]
SEARCH_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 90.0]
ALIGN_ARM_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 90.0]  # 3축=90°, 5축=90° 정렬 기준 자세

J1_LIMIT = (-120.0, 120.0)
J2_LIMIT = (-30.0, 30.0)
J5_LIMIT = (45.0, 135.0)

# 이동량(delta)에만 적용되는 방향 부호
# 회전이 반대면 BASE_YAW_SIGN = -1.0, 직진/후진이 반대면 BASE_FWD_SIGN = -1.0
BASE_YAW_SIGN = 1.0
BASE_FWD_SIGN = 1.0
MAX_YAW_STEP_DEG = 30.0     # 1스텝 최대 제자리 회전량 (deg)
MAX_FWD_STEP_M = 0.12     # 1스텝 최대 직진/후진 거리 (m)
MIN_DAMP_SCALE = 0.7      # 근접(원 크기 증가) 시 최소 감속 비율


def _get_stage_id(stage) -> int:
    return UsdUtils.StageCache.Get().GetId(stage).ToLongInt()


def _resolve_robot_and_camera(stage) -> Tuple[str, str, str]:
    root_path = None
    for cand in ("/World/ridgeback_m0609", "/World/ridgeback", "/ridgeback"):
        if stage.GetPrimAtPath(cand).IsValid():
            root_path = cand
            break
    if root_path is None:
        for p in stage.Traverse():
            if "ridgeback" in p.GetName().lower():
                root_path = p.GetPath().pathString
                break
    if root_path is None:
        raise RuntimeError("씬에서 ridgeback 로봇 프림을 찾지 못했습니다.")

    root_prim = stage.GetPrimAtPath(root_path)
    art_path = root_path
    if not root_prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        for p in Usd.PrimRange(root_prim):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                art_path = p.GetPath().pathString
                break

    cam_path = None
    for p in Usd.PrimRange(root_prim):
        if p.IsA(UsdGeom.Camera) and p.GetName() == "Camera_OmniVision_OV9782_Color":
            cam_path = p.GetPath().pathString
            break
    if cam_path is None:
        raise RuntimeError("Camera_OmniVision_OV9782_Color 카메라를 찾지 못했습니다.")

    return root_path, art_path, cam_path


def _find_base_joint_indices(dof_names) -> Tuple[Optional[int], Optional[int], Optional[int]]:
    """더미 베이스의 X, Y, Yaw(revolute_z) 관절 인덱스를 탐색합니다."""
    x_idx = None
    y_idx = None
    yaw_idx = None

    for i, name in enumerate(dof_names):
        low = name.lower()
        if "dummy_base" in low or "prismatic" in low or "revolute_z" in low:
            if x_idx is None and ("prismatic_x" in low or low.endswith(("_x_joint", "_x"))):
                x_idx = i
            elif y_idx is None and ("prismatic_y" in low or low.endswith(("_y_joint", "_y"))):
                y_idx = i
            elif yaw_idx is None and ("revolute_z" in low or "yaw" in low):
                yaw_idx = i

    return x_idx, y_idx, yaw_idx


def _boost_base_drives(stage, root_path: str, joint_names) -> None:
    """베이스 관절 드라이브의 강성/감쇠가 낮을 경우 구동 가능한 수준으로 보정합니다."""
    target_set = {n for n in joint_names if n}
    if not target_set:
        return
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        return
    for p in Usd.PrimRange(root):
        if p.GetName() in target_set and p.IsA(UsdPhysics.Joint):
            for axis in ("linear", "transX", "transY", "angular", "rotZ"):
                drive = UsdPhysics.DriveAPI.Get(p, axis)
                if drive:
                    stiff = drive.GetStiffnessAttr().Get()
                    damp = drive.GetDampingAttr().Get()
                    if stiff is not None and stiff < 1e3:
                        drive.GetStiffnessAttr().Set(1e6)
                    if damp is not None and damp < 1e2:
                        drive.GetDampingAttr().Set(1e5)


def _get_shared_annotator(stage, cam_path: str):
    stage_id = _get_stage_id(stage)
    cache = getattr(builtins, "_FIND_SPILL_CAM_CACHE", None)

    if (
        cache is None
        or cache.get("cam_path") != cam_path
        or cache.get("stage_id") != stage_id
        or cache.get("res") != CAM_RES
    ):
        rp = rep.create.render_product(cam_path, CAM_RES)
        ann = rep.AnnotatorRegistry.get_annotator("rgb")
        ann.attach([rp])
        try:
            rep.orchestrator.run()
        except Exception:
            pass
        cache = {"stage_id": stage_id, "cam_path": cam_path, "res": CAM_RES, "rp": rp, "ann": ann}
        builtins._FIND_SPILL_CAM_CACHE = cache

    return cache["ann"]


def _extract_rgb_array(raw):
    if raw is None:
        return None
    if isinstance(raw, dict):
        raw = raw.get("data")
    if raw is None:
        return None
    arr = np.asarray(raw)
    if arr.size == 0:
        return None
    if arr.ndim == 1 and arr.size == CAM_RES[0] * CAM_RES[1] * 4:
        arr = arr.reshape((CAM_RES[1], CAM_RES[0], 4))
    if arr.ndim != 3 or arr.shape[0] < 32 or arr.shape[1] < 32:
        return None
    if arr.dtype != np.uint8:
        arr = np.clip(arr * (255.0 if arr.max() <= 1.0 else 1.0), 0, 255).astype(np.uint8)
    return arr[:, :, :3]


def _compute_circularity(contour: np.ndarray, area: float) -> float:
    perim = float(cv2.arcLength(contour, True))
    if perim <= 1e-5 or area <= 1e-5:
        return 0.0
    circ = (4.0 * math.pi * area) / (perim * perim)
    return max(0.0, min(1.0, circ))


def _select_circular_spill_segment(roi_rgb: np.ndarray):
    r = roi_rgb[:, :, 0].astype(np.float32)
    g = roi_rgb[:, :, 1].astype(np.float32)
    b = roi_rgb[:, :, 2].astype(np.float32)
    mean_rgb = (r + g + b) / 3.0

    raw_mask = (
        ((g - r) > 6.0)
        & ((g - b) > 4.0)
        & (g > 12.0)
        & (mean_rgb < 145.0)
    ).astype(np.uint8)

    if not np.any(raw_mask):
        return None

    if HAS_CV2:
        kernel = np.ones((3, 3), np.uint8)
        closed = cv2.morphologyEx(raw_mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        cleaned = cv2.morphologyEx(closed, cv2.MORPH_OPEN, kernel, iterations=1)

        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        best_score = -1.0
        best_cnt = None
        best_circ = 0.0

        for cnt_pts in contours:
            area = float(cv2.contourArea(cnt_pts))
            if area < MIN_SPILL_PIXELS:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt_pts)
            aspect = max(bw, bh) / float(max(1, min(bw, bh)))
            if aspect > 4.5:
                continue

            circ = _compute_circularity(cnt_pts, area)
            norm_area = min(1.0, area / 450.0)
            score = 0.55 * circ + 0.45 * norm_area
            if score > best_score:
                best_score = score
                best_cnt = cnt_pts
                best_circ = circ

        if best_cnt is None:
            return None

        seg_mask = np.zeros_like(raw_mask, dtype=np.uint8)
        cv2.drawContours(seg_mask, [best_cnt], -1, 1, thickness=-1)
        final_mask = (seg_mask > 0) & (cleaned > 0)
        if int(np.count_nonzero(final_mask)) < MIN_SPILL_PIXELS:
            final_mask = seg_mask > 0

        cnt_px = int(np.count_nonzero(final_mask))
        moments = cv2.moments(final_mask.astype(np.uint8))
        if moments["m00"] > 1e-5:
            cx = float(moments["m10"] / moments["m00"])
            cy = float(moments["m01"] / moments["m00"])
        else:
            ys, xs = np.nonzero(final_mask)
            cx, cy = float(xs.mean()), float(ys.mean())

        bx, by, bw, bh = cv2.boundingRect(best_cnt)
        return final_mask, best_cnt, (bx, by, bx + bw, by + bh, cx, cy, cnt_px, best_circ)

    ys, xs = np.nonzero(raw_mask > 0)
    cnt_px = int(len(xs))
    if cnt_px < MIN_SPILL_PIXELS:
        return None
    x1, x2 = int(xs.min()), int(xs.max()) + 1
    y1, y2 = int(ys.min()), int(ys.max()) + 1
    return raw_mask.astype(bool), None, (x1, y1, x2, y2, float(xs.mean()), float(ys.mean()), cnt_px, 0.5)


def _analyze_frame(rgb: np.ndarray):
    vis = rgb.copy()
    h, w = vis.shape[:2]
    roi_h = max(20, int(h * ROI_BOTTOM_RATIO))
    target_u = w * 0.5
    target_v = roi_h * 0.5

    seg_res = _select_circular_spill_segment(vis[:roi_h])

    vis[max(0, roi_h - 1) : min(h, roi_h + 1), :] = [180, 180, 90]

    tu, tv = int(round(target_u)), int(round(target_v))
    vis[max(0, tv - 1) : min(h, tv + 1), max(0, tu - 8) : min(w, tu + 8)] = [255, 255, 255]
    vis[max(0, tv - 8) : min(h, tv + 8), max(0, tu - 1) : min(w, tu + 1)] = [255, 255, 255]

    det_info = None
    if seg_res is not None:
        seg_mask, contour, (x1, y1, x2, y2, cx, cy, cnt, circ) = seg_res
        roi_vis = vis[:roi_h]
        roi_vis[seg_mask] = (
            roi_vis[seg_mask].astype(np.float32) * 0.55 + np.array([0.0, 220.0, 90.0]) * 0.45
        ).astype(np.uint8)

        r = roi_vis[:, :, 0].astype(np.float32)
        g = roi_vis[:, :, 1].astype(np.float32)
        b = roi_vis[:, :, 2].astype(np.float32)

        area_s = min(1.0, cnt / 450.0)
        cont_s = min(1.0, max(0.0, float(np.mean(g[seg_mask] - np.maximum(r[seg_mask], b[seg_mask]))) / 30.0))
        circ_s = circ
        conf = (0.35 * area_s + 0.25 * cont_s + 0.40 * circ_s) * 100.0

        if HAS_CV2 and contour is not None:
            cv2.drawContours(roi_vis, [contour], -1, (0, 255, 120), 1)
            (ex, ey), er = cv2.minEnclosingCircle(contour)
            if er >= 3.0:
                cv2.circle(roi_vis, (int(round(ex)), int(round(ey))), int(round(er)), (80, 220, 255), 1)
            cv2.drawMarker(vis, (int(round(cx)), int(round(cy))), (255, 60, 60), cv2.MARKER_CROSS, 10, 1)
            cv2.putText(
                vis,
                f"Spill {conf:.1f}% C:{circ:.2f}",
                (x1, max(14, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.40,
                (0, 255, 120),
                1,
            )

        det_info = (cx, cy, target_u, target_v, cnt, conf, circ)

    rgba = np.ascontiguousarray(np.dstack([vis, np.full((h, w), 255, dtype=np.uint8)]), dtype=np.uint8)
    return det_info, rgba


async def _get_ready_articulation(stage, prim_path: str) -> SingleArticulation:
    app = omni.kit.app.get_app()
    tl = omni.timeline.get_timeline_interface()
    if not tl.is_playing():
        tl.play()

    for _ in range(15):
        await app.next_update_async()

    stage_id = _get_stage_id(stage)
    art_cache = getattr(builtins, "_FS_ART_CACHE", None)
    if art_cache is not None and art_cache.get("key") == (stage_id, prim_path):
        art = art_cache["art"]
        q = art.get_joint_positions()
        if q is not None and np.asarray(q).ndim >= 1 and len(q) >= 6:
            return art

    last_err = None
    for attempt in range(20):
        try:
            sim_view = physics_tensors.create_simulation_view("numpy")
            art = SingleArticulation(prim_path=prim_path, name=f"find_spill_arm_{attempt}")
            art.initialize(physics_sim_view=sim_view)
            q = art.get_joint_positions()
            dof_names = art.dof_names
            if dof_names and len(dof_names) >= 6 and q is not None and np.asarray(q).ndim >= 1 and len(q) >= 6:
                builtins._FS_SIM_VIEW = sim_view
                builtins._FS_ART_CACHE = {"key": (stage_id, prim_path), "art": art}
                return art
        except Exception as e:
            last_err = e

        for _ in range(6):
            await app.next_update_async()

    raise RuntimeError(f"Articulation 초기화 실패 ({prim_path}): {last_err}")


def stop(close_viewer: bool = False) -> None:
    t = getattr(builtins, "_FS_RUN_TASK", None)
    if t is not None and not t.done():
        t.cancel()
    builtins._FS_RUN_TASK = None

    if close_viewer:
        vt = getattr(builtins, "_FS_CV_TASK", None)
        if vt is not None and not vt.done():
            vt.cancel()
        vw = getattr(builtins, "_FS_CV_WIN", None)
        if vw is not None:
            vw.visible = False


def _ensure_viewer_open(stage, cam_path: str):
    vw = getattr(builtins, "_FS_CV_WIN", None)
    vt = getattr(builtins, "_FS_CV_TASK", None)
    if vw is not None and vw.visible and vt is not None and not vt.done():
        return

    if vt is not None and not vt.done():
        vt.cancel()

    ann = _get_shared_annotator(stage, cam_path)
    provider = ui.ByteImageProvider()
    win = ui.Window("Spill CV Viewer (OV9782 Color)", width=660, height=480)
    with win.frame:
        with ui.VStack(spacing=6):
            status_lbl = ui.Label("카메라 스트림 연결 중...", height=24)
            ui.ImageWithProvider(provider, width=640, height=400)

    async def _viewer_loop():
        app = omni.kit.app.get_app()
        while win.visible:
            try:
                rgb = _extract_rgb_array(ann.get_data())
                if rgb is not None:
                    det, rgba = _analyze_frame(rgb)
                    h, w = rgba.shape[:2]
                    provider.set_bytes_data(rgba.flatten().tolist(), [w, h])
                    if det is not None:
                        cx, cy, _, _, cnt, conf, circ = det
                        status_lbl.text = (
                            f"[원형검출] 신뢰도: {conf:.1f}% | 원형도: {circ:.2f} | "
                            f"면적: {cnt}px | 무게중심: ({int(round(cx))}, {int(round(cy))})"
                        )
                    else:
                        status_lbl.text = "[미검출] 신뢰도: 0.0% | 오염물 탐색 중..."
            except asyncio.CancelledError:
                break
            except Exception:
                traceback.print_exc(file=sys.stdout)
                break
            await app.next_update_async()
            await app.next_update_async()

    builtins._FS_CV_WIN = win
    builtins._FS_CV_TASK = asyncio.ensure_future(_viewer_loop())


def start(hold_sec: float = 2.0, show_viewer: bool = True, move_base: bool = True):
    """오염물 탐색·팔 정렬 후, 3·5축 90도 자세에서 제자리 회전과 직진/후진만으로 십자선에 맞춥니다."""
    stop(close_viewer=False)

    tl = omni.timeline.get_timeline_interface()
    if not tl.is_playing():
        tl.play()

    stage = omni.usd.get_context().get_stage()
    root_path, art_path, cam_path = _resolve_robot_and_camera(stage)
    ann = _get_shared_annotator(stage, cam_path)

    if show_viewer:
        _ensure_viewer_open(stage, cam_path)

    async def _track_run():
        try:
            app = omni.kit.app.get_app()
            cur_stage = omni.usd.get_context().get_stage()
            art = await _get_ready_articulation(cur_stage, art_path)
            names = list(art.dof_names)
            arm_idx = np.array([names.index(f"joint_{i}") for i in range(1, 7)])

            x_idx, y_idx, yaw_idx = _find_base_joint_indices(names)
            _boost_base_drives(
                cur_stage,
                root_path,
                [names[i] for i in (x_idx, y_idx, yaw_idx) if i is not None],
            )

            def get_arm_deg() -> np.ndarray:
                q = art.get_joint_positions()
                if q is None or np.asarray(q).ndim < 1 or len(q) <= int(arm_idx.max()):
                    raise RuntimeError("관절 위치 반환값이 유효하지 않습니다.")
                return np.degrees(np.asarray(q, float)[arm_idx])

            def get_base_xy_yaw() -> Tuple[float, float, float]:
                q = np.asarray(art.get_joint_positions(), dtype=np.float64)
                qx = float(q[x_idx]) if x_idx is not None and x_idx < len(q) else 0.0
                qy = float(q[y_idx]) if y_idx is not None and y_idx < len(q) else 0.0
                qyaw = float(q[yaw_idx]) if yaw_idx is not None and yaw_idx < len(q) else 0.0
                return qx, qy, qyaw

            async def move_deg(goal):
                start_q = get_arm_deg()
                goal_q = np.asarray(goal, float)
                frames = max(18, int(np.abs(goal_q - start_q).max() / 70.0 * 60.0))
                for i in range(1, frames + 1):
                    s = i / float(frames)
                    s = s * s * (3.0 - 2.0 * s)
                    q = np.radians(start_q + (goal_q - start_q) * s)
                    art.apply_action(ArticulationAction(joint_positions=q, joint_indices=arm_idx))
                    await app.next_update_async()
                for _ in range(25):
                    art.apply_action(ArticulationAction(joint_positions=np.radians(goal_q), joint_indices=arm_idx))
                    await app.next_update_async()

            async def rotate_in_place_smooth(start_yaw: float, target_yaw: float, frames: int = 8):
                """x, y는 고정하고 제자리 회전(yaw)만 부드럽게 수행합니다."""
                if yaw_idx is None:
                    return
                idx_arr = np.array([yaw_idx], dtype=np.int32)
                for i in range(1, frames + 1):
                    a = i / float(frames)
                    a = a * a * (3.0 - 2.0 * a)
                    val = start_yaw + (target_yaw - start_yaw) * a
                    art.apply_action(
                        ArticulationAction(
                            joint_positions=np.array([val], dtype=np.float32),
                            joint_indices=idx_arr,
                        )
                    )
                    await app.next_update_async()

            async def drive_forward_smooth(start_x: float, start_y: float, cur_yaw: float, dist_m: float, frames: int = 8):
                """현재 바라보는 방향(cur_yaw)으로만 직진/후진합니다 (횡이동 없음)."""
                if x_idx is None or y_idx is None:
                    return
                target_x = start_x + dist_m * math.cos(cur_yaw)
                target_y = start_y + dist_m * math.sin(cur_yaw)
                idx_arr = np.array([x_idx, y_idx], dtype=np.int32)
                s_arr = np.array([start_x, start_y], dtype=np.float32)
                t_arr = np.array([target_x, target_y], dtype=np.float32)
                for i in range(1, frames + 1):
                    a = i / float(frames)
                    a = a * a * (3.0 - 2.0 * a)
                    pos = s_arr + (t_arr - s_arr) * a
                    art.apply_action(ArticulationAction(joint_positions=pos, joint_indices=idx_arr))
                    await app.next_update_async()

            async def read_det():
                for _ in range(12):
                    rgb = _extract_rgb_array(ann.get_data())
                    if rgb is not None:
                        det, _ = _analyze_frame(rgb)
                        if det is not None:
                            return det[:5]
                    await app.next_update_async()
                return None

            async def align_base_diff_drive():
                """3·5축 90도 자세에서 제자리 회전 -> 직진/후진만으로 십자선을 맞추고 즉시 정지합니다."""
                if not move_base or (x_idx is None and yaw_idx is None):
                    return

                await move_deg(ALIGN_ARM_DEG)

                for step_i in range(80):
                    det = await read_det()
                    if det is None:
                        print(f"[find_spill] 베이스 이동 중 오염물 미검출 -> 정지 (step {step_i + 1})")
                        break

                    u, v, target_x, target_y, cnt = det
                    err_u = target_x - u  # >0: 오염물이 왼쪽 -> 반시계(+) 회전
                    err_v = target_y - v  # >0: 오염물이 위쪽(멀리) -> 전진(+)

                    if abs(err_u) <= CENTER_TOLERANCE_PX and abs(err_v) <= CENTER_TOLERANCE_PX:
                        print(
                            f"[find_spill] 3·5축 90° 십자선 조준 완료 -> 정지: "
                            f"중심=({u:.0f}, {v:.0f}) / 십자선=({target_x:.0f}, {target_y:.0f}), 면적={cnt}px"
                        )
                        break

                    area_damp = float(np.clip(700.0 / max(float(cnt), 700.0), MIN_DAMP_SCALE, 1.0))
                    cur_x, cur_y, cur_yaw = get_base_xy_yaw()

                    # 1) 좌우가 벗어나 있으면 제자리 회전만 먼저 수행
                    if yaw_idx is not None and abs(err_u) > YAW_ALIGN_PX:
                        dyaw_deg = BASE_YAW_SIGN * float(
                            np.clip(0.055 * err_u * area_damp, -MAX_YAW_STEP_DEG, MAX_YAW_STEP_DEG)
                        )
                        await rotate_in_place_smooth(cur_yaw, cur_yaw + math.radians(dyaw_deg), frames=8)
                        continue

                    # 2) 좌우가 맞았으면 현재 바라보는 방향으로 직진/후진만 수행
                    if abs(err_v) > CENTER_TOLERANCE_PX:
                        dist_m = BASE_FWD_SIGN * float(
                            np.clip(0.0010 * err_v * area_damp, -MAX_FWD_STEP_M, MAX_FWD_STEP_M)
                        )
                        await drive_forward_smooth(cur_x, cur_y, cur_yaw, dist_m, frames=8)
                    elif yaw_idx is not None and abs(err_u) > CENTER_TOLERANCE_PX:
                        # 세로는 맞고 가로만 미세 오차(5~7px) 남은 경우 미세 제자리 회전
                        dyaw_deg = BASE_YAW_SIGN * float(
                            np.clip(0.04 * err_u * area_damp, -MAX_YAW_STEP_DEG, MAX_YAW_STEP_DEG)
                        )
                        await rotate_in_place_smooth(cur_yaw, cur_yaw + math.radians(dyaw_deg), frames=8)

            cancelled = False
            try:
                await move_deg(HOME_DEG)
                await move_deg(SEARCH_DEG)

                det0 = await read_det()
                if det0 is None:
                    scan_poses = [
                        (25.0, 90.0), (-25.0, 90.0), (50.0, 90.0), (-50.0, 90.0),
                        (0.0, 72.0), (25.0, 72.0), (-25.0, 72.0), (45.0, 72.0), (-45.0, 72.0),
                    ]
                    for j1, j5 in scan_poses:
                        await move_deg([j1, 0.0, 90.0, 0.0, j5, 90.0])
                        det0 = await read_det()
                        if det0 is not None:
                            break

                if det0 is not None:
                    u0, v0, tu, tv, _ = det0
                    cur = get_arm_deg().copy()
                    probe = 2.5
                    p1 = cur.copy(); p1[0] = np.clip(p1[0] + probe, *J1_LIMIT)
                    await move_deg(p1); det1 = await read_det() or det0
                    p2 = p1.copy()
                    p2[1] = np.clip(p2[1] + probe * 0.25, *J2_LIMIT)
                    p2[4] = np.clip(p2[4] + probe * 0.75, *J5_LIMIT)
                    await move_deg(p2); det2 = await read_det() or det1

                    jac = np.column_stack([
                        [det1[0] - u0, det1[1] - v0],
                        [det2[0] - det1[0], det2[1] - det1[1]],
                    ]) / probe
                    cur = p2.copy()

                    for _ in range(30):
                        det = await read_det()
                        if det is None:
                            break
                        u, v, target_x, target_y, cnt = det
                        dp = np.array([target_x - u, target_y - v])
                        if abs(dp[0]) <= 3.0 and abs(dp[1]) <= 3.0:
                            print(
                                f"[find_spill] ROI 세그먼트 중앙 정렬 완료: 픽셀=({u:.0f}, {v:.0f}) -> "
                                f"목표=({target_x:.0f}, {target_y:.0f}), 면적={cnt}px"
                            )
                            break
                        dq = np.clip(
                            np.linalg.solve(jac.T @ jac + 1.2 * np.eye(2), jac.T @ (0.55 * dp)),
                            -3.0,
                            3.0,
                        )
                        cur[0] = float(np.clip(cur[0] + dq[0], *J1_LIMIT))
                        cur[1] = float(np.clip(cur[1] + 0.25 * dq[1], *J2_LIMIT))
                        cur[4] = float(np.clip(cur[4] + 0.75 * dq[1], *J5_LIMIT))
                        for _ in range(6):
                            art.apply_action(ArticulationAction(joint_positions=np.radians(cur), joint_indices=arm_idx))
                            await app.next_update_async()

                    # 팔 정렬 후 3·5축 90도 자세에서 제자리 회전 + 직진/후진으로 십자선 정렬
                    await align_base_diff_drive()

                    for _ in range(max(1, int(round(hold_sec * 60.0)))):
                        await app.next_update_async()
                else:
                    print("[find_spill] 화면에서 오염물을 찾지 못했습니다.")
            except asyncio.CancelledError:
                cancelled = True
                raise
            finally:
                if not cancelled:
                    await move_deg(HOME_DEG)
                    print("[find_spill] 홈 복귀 완료")
        except asyncio.CancelledError:
            pass
        except Exception:
            traceback.print_exc(file=sys.stdout)

    builtins._FS_RUN_TASK = asyncio.ensure_future(_track_run())
    return builtins._FS_RUN_TASK