"""
LiquidVacuum(HandleStop) <-> tool0 록맨 1자 장착 -> 작업 자세 확인 -> 홀스터 원위치 반납 -> 초기 0도 복귀
"""
import asyncio
import sys
import traceback

import numpy as np
import omni.kit.app
import omni.timeline

# 실제 m0609_motion.py가 들어있는 경로 자동 등록 (Videos / A_2_Rokey 양쪽 호환)
for cand_dir in (
    "/home/rokey/A_2_Rokey/isaac_sim/assets/Collected_main_robot",
    "/home/rokey/Videos/A_2_Rokey/isaac_sim/assets/Collected_main_robot",
):
    if cand_dir not in sys.path:
        sys.path.insert(0, cand_dir)

sys.modules.pop("m0609_motion", None)
from m0609_motion import M0609MotionController

TARGET_TOOL = "LiquidVacuum"
SUB_TARGET = "HandleStop"


async def main():
    try:
        timeline = omni.timeline.get_timeline_interface()
        if not timeline.is_playing():
            timeline.play()
            for _ in range(20):
                await omni.kit.app.get_app().next_update_async()

        ctrl = M0609MotionController(robot_prim_path="/ridgeback", tcp_frame="tool0", speed_scale=0.30)

        # 0) 항상 로봇팔 첫 위치(모든 조인트 0도)로 깔끔하게 초기화
        await ctrl.reset_arm_to_zero()

        # 1) 거치대에 꽂혀 있을 때의 HandleStop 상단 원 중심 좌표 기억 (나중에 반납할 때도 동일 좌표 사용)
        tool_info = ctrl.get_tool_info(TARGET_TOOL, sub_target=SUB_TARGET)
        dock_top_w = tool_info["top_center_w"].copy()
        down_quat = ctrl.get_flange_down_world_quat(yaw_deg=180.0)

        pre_dock_w = dock_top_w + np.array([0.0, 0.0, 0.14])   # HandleStop 14cm 위 정렬
        contact_w  = dock_top_w + np.array([0.0, 0.0, 0.001])  # HandleStop 윗면 1mm 밀착
        extract_w  = dock_top_w + np.array([0.0, 0.0, 0.22])   # 홀스터 걸림 없이 22cm 수직 인출

        print(f"[1] '{TARGET_TOOL}/{SUB_TARGET}' 상단 좌표: {np.round(dock_top_w, 3)} m")

        # 2) 장착 시퀀스: 홀스터 위 정렬(moveJ) -> 수직 하강(moveL) -> 록맨 체결 -> 수직 인출(moveL)
        await ctrl.moveJ(target_world_pos=pre_dock_w, target_world_quat=down_quat, speed_scale=0.32)
        await ctrl.moveL(target_world_pos=contact_w, target_world_quat=down_quat, speed_scale=0.15)

        ctrl.attach_tool(TARGET_TOOL, sub_target=SUB_TARGET)
        for _ in range(15):
            await omni.kit.app.get_app().next_update_async()

        await ctrl.moveL(target_world_pos=extract_w, target_world_quat=down_quat, speed_scale=0.18)

        # 3) 전면 작업 대기 자세(HOME_DEG)로 이동해 체결 확인 (추후 여기에 바닥 Puddle 청소 moveL 삽입)
        await ctrl.moveJ(target_deg=ctrl.HOME_DEG, speed_scale=0.28)
        for _ in range(60):  # 약 1초 대기
            await omni.kit.app.get_app().next_update_async()

        # 4) 반납 시퀀스: 홀스터 상공 복귀(moveJ) -> 수직 하강 반납(moveL) -> 분리 및 홀스터 잠금 -> 수직 이탈(moveL)
        print("[2] 작업 종료 -> 거치대(Holster) 원위치 반납 시작")
        await ctrl.moveJ(target_world_pos=extract_w, target_world_quat=down_quat, speed_scale=0.28)
        await ctrl.moveL(target_world_pos=contact_w, target_world_quat=down_quat, speed_scale=0.15)

        ctrl.detach_tool()
        ctrl.lock_holster(TARGET_TOOL)
        for _ in range(15):
            await omni.kit.app.get_app().next_update_async()

        await ctrl.moveL(target_world_pos=pre_dock_w, target_world_quat=down_quat, speed_scale=0.20)

        # 5) 마지막으로 로봇팔 초기 직립 위치([0, 0, 0, 0, 0, 0])로 복귀
        await ctrl.moveJ(target_deg=ctrl.ZERO_DEG, speed_scale=0.30)
        print("[Done] 장착 -> 인출 -> 전면 이동 -> 홀스터 반납 -> 초기 0도 복귀 전 과정 완료!")

    except Exception:
        print("[Error] 실행 중 예외 발생:")
        traceback.print_exc()


asyncio.ensure_future(main())