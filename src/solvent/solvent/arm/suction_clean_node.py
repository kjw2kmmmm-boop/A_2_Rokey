"""
suction_clean_node: 마스터 로봇 수직 흡입 청소 (1차 통합). 청소기를 집지 않고 그리퍼 끝을 오염 중심에 수직으로 내린다.

leak_response 가 보내는 CleanArea 를 받는다. arm_control 의 청소기 방식 서버와 같은 이름이므로
같이 켤 때는 arm_control 의 청소 서버를 끈다 (arm_control.launch.py clean_server:=false).

액션 서버
  /arm_control/clean_area (solvent_interfaces/action/CleanArea)
    TF map→base_link 로 오염 중심을 로봇 기준으로 바꾸고 suction_arm_plan.plan_suction 으로 경로를 구한다
    → 대기 자세 → 수직 하강 → 흡입 유지 → (선택) 시험 누출 지우기 → 수직 상승 → 접는 자세
서비스 서버 (verify_stub_enabled 일 때만, 1차 통합 전용)
  /vision/verify_area (VerifyArea): 청소 전 '남음', 이 노드가 흡입을 끝낸 사건은 '깨끗함'. wrist_inspector 와 같이 켜지 않는다
서비스 클라이언트
  /leak_scenario/clear (std_srvs/Trigger): clear_spill_after_suction 일 때 흡입 뒤 시험 누출을 지운다
구독·발행·TF: amr_control_node 와 같다 (/m0609/joint_states, /m0609/joint_command, map→base_link)
  밸브 액션(/amr_control/close_valve)도 부모에서 열리므로 launch 에서 안 쓰는 이름으로 돌린다
파라미터: amr_control.yaml + suction_arm.yaml (+ verify_margin_m 은 leak_response.yaml 과 같게)
안전
  - 경로가 없거나 몸체·바닥에 닿는 경로면 팔을 움직이지 않고 실패한다
  - 관절 상태 끊김·시간 초과·취소·종료 때 지금 자세에 멈춘다 (부모의 _follow, _hold)
  - 흡입 구간만 상판 여유를 줄인다 (suction_arm.yaml body_margin_m). 다른 동작은 팀 기본값 그대로
"""
import time

import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from solvent.arm.amr_control_node import AmrControlNode, Canceled, StepFailed
from solvent.arm.phase1_verify_stub import Phase1VerifyStub
from solvent.arm.suction_arm_plan import plan_suction, spill_in_base, SuctionOptions
from solvent.common.constants import (
    CLEAN_AREA_ACTION, LEAK_CLEAR_SERVICE, MAP_FRAME, VERIFY_AREA_SERVICE,
)
from solvent.common.node_runner import run_node
from solvent_interfaces.action import CleanArea
from solvent_interfaces.msg import SpillRegion
from solvent_interfaces.srv import VerifyArea
from std_srvs.srv import Trigger

STAGE_PLANNING = 'PLANNING'
STAGE_APPROACHING = 'APPROACHING'
STAGE_CLEANING = 'CLEANING'
STAGE_LOOKING = 'LOOKING'       # CleanArea 피드백 이름을 그대로 쓴다 (끝나면 접는 자세로 돌아감)


class SuctionCleanNode(AmrControlNode):
    """CleanArea(수직 흡입) 액션 서버 + 1차 확인 대역."""

    def __init__(self) -> None:
        """파라미터를 읽고 액션·서비스를 연다. 설정이 잘못되면 ValueError (노드를 시작하지 않음)."""
        super().__init__('suction_clean_node')
        declare = self.declare_parameter
        defaults = SuctionOptions()
        self.suction_options = SuctionOptions(
            hover_m=float(declare('hover_m', defaults.hover_m).value),
            tip_clearance_m=float(declare('tip_clearance_m', defaults.tip_clearance_m).value),
            line_step_m=float(declare('line_step_m', defaults.line_step_m).value),
            body_half_m=tuple(self.body_half_m),
            deck_top_m=float(self.deck_top_m),
            body_margin_m=float(declare('suction_body_margin_m', defaults.body_margin_m).value),
            floor_margin_m=float(declare('floor_margin_m', defaults.floor_margin_m).value),
            wrist_yaw_offsets_deg=tuple(float(v) for v in declare(
                'wrist_yaw_offsets_deg', list(defaults.wrist_yaw_offsets_deg)).value))
        self.floor_z_m = float(declare('floor_z_m', -0.026).value)
        self.suction_hold_sec = float(declare('suction_hold_sec', 1.8).value)
        self.suction_speed_rad_s = float(declare('suction_speed_rad_s', 0.25).value)
        self.clear_spill_after_suction = bool(declare('clear_spill_after_suction', True).value)
        self.clear_timeout_sec = float(declare('clear_timeout_sec', 2.0).value)
        verify_stub = bool(declare('verify_stub_enabled', False).value)
        verify_margin_m = float(declare('verify_margin_m', 0.10).value)
        self._check_suction_parameters()

        group = ReentrantCallbackGroup()
        self.stub = Phase1VerifyStub(verify_margin_m) if verify_stub else None
        self.clear_client = self.create_client(Trigger, LEAK_CLEAR_SERVICE, callback_group=group)
        self.clean_server = ActionServer(
            self, CleanArea, CLEAN_AREA_ACTION, execute_callback=self._execute_clean,
            goal_callback=self._on_clean_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        if self.stub is not None:
            self.create_service(VerifyArea, VERIFY_AREA_SERVICE, self._on_verify,
                                callback_group=group)
        self.get_logger().info(
            f'수직 흡입 준비: {CLEAN_AREA_ACTION}'
            + (f', 1차 확인 대역 {VERIFY_AREA_SERVICE}' if self.stub else ''))

    def _check_suction_parameters(self) -> None:
        options = self.suction_options
        for name, value in (('hover_m', options.hover_m),
                            ('tip_clearance_m', options.tip_clearance_m),
                            ('line_step_m', options.line_step_m),
                            ('suction_body_margin_m', options.body_margin_m),
                            ('suction_speed_rad_s', self.suction_speed_rad_s),
                            ('clear_timeout_sec', self.clear_timeout_sec)):
            if not value > 0.0:
                raise ValueError(f'{name} 는 0 보다 커야 합니다: {value}')
        if options.hover_m <= options.tip_clearance_m:
            raise ValueError('hover_m 은 tip_clearance_m 보다 커야 합니다')
        if self.suction_hold_sec < 0.0 or not options.wrist_yaw_offsets_deg:
            raise ValueError('suction_hold_sec ≥ 0, wrist_yaw_offsets_deg 는 비울 수 없습니다')

    # ── 확인 대역 ─────────────────────────────────────────
    def _on_verify(self, request: VerifyArea.Request, response: VerifyArea.Response):
        response.header.stamp = self.get_clock().now().to_msg()
        response.header.frame_id = request.header.frame_id or MAP_FRAME
        boxes = [(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in request.regions]
        try:
            answer = self.stub.answer(request.incident_id, boxes)
        except ValueError as error:
            response.success, response.message = False, str(error)
            response.verdict = VerifyArea.Response.UNKNOWN
            return response
        response.success, response.message = True, answer.message
        response.verdict = answer.verdict
        response.remaining = [SpillRegion(x_min_m=b[0], y_min_m=b[1], x_max_m=b[2], y_max_m=b[3])
                              for b in answer.remaining]
        response.residual_area_m2 = float(answer.residual_area_m2)
        response.coverage = 1.0
        self.get_logger().info(f'[incident={request.incident_id}] {answer.message}')
        return response

    # ── 흡입 ─────────────────────────────────────────────
    def _on_clean_goal(self, goal: CleanArea.Goal) -> GoalResponse:
        with self._lock:
            if self._busy:
                self.get_logger().warn(f'[incident={goal.incident_id}] 다른 작업 중이라 거절')
                return GoalResponse.REJECT
            if not goal.regions or goal.header.frame_id not in ('', MAP_FRAME):
                self.get_logger().warn(f'[incident={goal.incident_id}] 구역이 없거나 map 이 아니라 거절')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute_clean(self, goal_handle) -> CleanArea.Result:
        goal = goal_handle.request
        tag = f'[incident={goal.incident_id}][attempt={goal.attempt}]'
        result = CleanArea.Result()
        log = self.get_logger()
        try:
            self._clean_feedback(goal_handle, STAGE_PLANNING, 0.0)
            center = _regions_center(goal.regions)
            spill_xy = spill_in_base(center, self._base_in_map())
            current = self._measured(self.arm_joint_names)
            if current is None:
                raise StepFailed('[ROBOT_ERROR] 관절 상태 없음')
            seeds = np.array(self.ik_seeds_rad, float).reshape(-1, 6)
            plan = plan_suction(self.model, spill_xy, self.floor_z_m, current,
                                self.home_joints_rad, seeds, self.suction_options)
            if not plan.success:
                raise StepFailed(f'[UNREACHABLE] {plan.reason}')
            log.info(f'{tag} 흡입 시작: 오염 중심 map ({center[0]:.3f}, {center[1]:.3f}), '
                     f'로봇 기준 ({spill_xy[0]:.3f}, {spill_xy[1]:.3f}) m')
            self._clean_feedback(goal_handle, STAGE_APPROACHING, 0.2)
            self._follow(goal_handle, plan.to_hover)
            self._clean_feedback(goal_handle, STAGE_CLEANING, 0.4)
            self._follow(goal_handle, plan.descend, self.suction_speed_rad_s)
            self._hold_for(goal_handle, self.suction_hold_sec)
            if self.clear_spill_after_suction:
                self._clear_spill(tag)
            self._follow(goal_handle, plan.ascend, self.suction_speed_rad_s)
            self._clean_feedback(goal_handle, STAGE_LOOKING, 0.8)
            self._follow(goal_handle, plan.to_home)
            if self.stub is not None:
                self.stub.mark_cleaned(goal.incident_id)
            result.success, result.message, result.coverage = True, '흡입 동작 완료', 1.0
            log.info(f'{tag} {result.message}')
            goal_handle.succeed()
        except Canceled:
            self._hold()
            result.success, result.message = False, '[CANCELED] 취소되어 지금 자세에서 멈춤'
            log.warn(f'{tag} {result.message}')
            goal_handle.canceled()
        except (StepFailed, ValueError) as error:
            self._hold()
            result.success, result.message = False, str(error)
            log.error(f'{tag} 실패, 지금 자세에서 멈춤: {error}')
            goal_handle.abort()
        finally:
            with self._lock:
                self._busy = False
        return result

    def _clean_feedback(self, goal_handle, stage: str, progress: float) -> None:
        self.get_logger().info(f'[incident={goal_handle.request.incident_id}] 단계 {stage}')
        goal_handle.publish_feedback(CleanArea.Feedback(stage=stage, progress=float(progress)))

    def _hold_for(self, goal_handle, duration_sec: float) -> None:
        """흡입 중 지금 목표를 유지한다 (취소·관절 상태 끊김은 바로 멈춘다)."""
        period = 1.0 / self.command_rate_hz
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            self._check_cancel(goal_handle)
            if self._measured(self.arm_joint_names) is None:
                raise StepFailed('[ROBOT_ERROR] 흡입 중 관절 상태가 끊김')
            if self._arm_target is not None:
                self._send(self._arm_target)
            time.sleep(period)

    def _clear_spill(self, tag: str) -> None:
        """시험 누출을 지운다. 실패해도 흡입 동작은 계속한다 (1차는 모션 완료만 본다)."""
        if not self.clear_client.wait_for_service(timeout_sec=self.clear_timeout_sec):
            self.get_logger().warn(f'{tag} {LEAK_CLEAR_SERVICE} 없음, 누출 지우기 건너뜀')
            return
        future = self.clear_client.call_async(Trigger.Request())
        deadline = time.monotonic() + self.clear_timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        response = future.result() if future.done() else None
        if response is None or not response.success:
            self.get_logger().warn(f'{tag} 누출 지우기 실패: '
                                   f'{"시간 초과" if response is None else response.message}')


def _regions_center(regions) -> tuple:
    """누출 구역(SpillRegion)들을 감싸는 사각형의 중심 (map, m)."""
    x_min = min(r.x_min_m for r in regions)
    y_min = min(r.y_min_m for r in regions)
    x_max = max(r.x_max_m for r in regions)
    y_max = max(r.y_max_m for r in regions)
    return (x_min + x_max) / 2.0, (y_min + y_max) / 2.0


def main(args=None) -> int:
    """노드를 MultiThreadedExecutor 로 실행한다 (액션 실행 중에도 관절 상태·TF 콜백이 돈다)."""
    return run_node(SuctionCleanNode, args=args, executor=MultiThreadedExecutor)


if __name__ == '__main__':
    raise SystemExit(main())
