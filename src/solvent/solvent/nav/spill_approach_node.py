"""
spill_approach_node: 누출 앞까지 이동하는 액션 서버. 이동 자체는 SpillNavigationNode 가 한다.

액션 서버
  /spill_approach/navigate (solvent_interfaces/action/NavigateToSpill)
    MODE_APPROACH: 누출에서 0.95 m (누출이 크면 더 멀리) 떨어져 누출을 바라보고 선다
    MODE_ADJUST: 회전 + 앞뒤 직진으로 distance_m (청소 거리 0.80 m) 에 맞춘다
  한 번에 하나만 받는다.
서비스
  /spill_approach/reset_fault (std_srvs/Trigger): 이동 실패로 잠긴 것을 푼다. 운영자가 로봇을 확인한 뒤 부른다
구독·TF·Nav2 액션: spill_navigation_node.py 와 같다
파라미터: spill_navigation.yaml + spill_approach.yaml

구조
  SpillNavigationNode 는 자기 콜백을 직접 돌리므로(spin_once) 메인 스레드에서만 실행한다.
  액션 서버는 다른 노드·스레드에서 받아 메인 스레드에 일을 넘기고 결과를 기다린다.

안전
  - 취소하면 진행 중인 Nav2 동작을 취소하고 실제 속도로 정지를 확인한 뒤 끝낸다
  - 이동 중 실패하면 잠긴다(fault). 정지가 확인된 '취소'만 잠그지 않는다
  - 처음 설 자리는 나중에 청소 거리까지 똑바로 다가갈 수 있는 곳만 고른다
  - 청소 거리로 다가갈 때는 이동하는 내내 차체 사각형과 누출 사이가 adjust_gap_m 보다 넓어야 한다
"""
from dataclasses import dataclass, field
import math
import queue
import threading
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from solvent.common.constants import MAP_FRAME, NAVIGATE_TO_SPILL_ACTION
from solvent.common.ros_msgs import require_positive
from solvent.nav.spill_approach_plan import approach_radius, disk_from_regions, smallest_gap
from solvent.nav.spill_boundary import bounds_from_regions, circle_for_regions, edge_reference
from solvent.nav.spill_geometry import clear_segment, Disk
from solvent.nav.spill_navigation_node import MotionResult, SpillNavigationNode
from solvent_interfaces.action import NavigateToSpill
from std_srvs.srv import Trigger

RESET_FAULT_SERVICE = '/spill_approach/reset_fault'
OPERATIONS = {NavigateToSpill.Goal.MODE_APPROACH: 'approach',
              NavigateToSpill.Goal.MODE_ADJUST: 'adjust'}
IDLE_SPIN_SEC = 0.05
WAIT_POLL_SEC = 0.05
SERVER_THREADS = 3          # 실행 대기 1 + 취소·서비스 콜백


class CancelRequested(RuntimeError):
    """요청한 쪽이 취소했다."""


class SpillApproachNavigation(SpillNavigationNode):
    """SpillNavigationNode + 취소, 누출 크기에 맞춘 접근 거리, 차체 사각형 간격 검사."""

    def __init__(self) -> None:
        """설정이 잘못되면 ValueError."""
        super().__init__()
        self.body_half_m = [float(v) for v in
                            self.declare_parameter('body_half_m', [0.466, 0.395]).value]
        if len(self.body_half_m) != 2:
            raise ValueError('body_half_m 는 [반 길이, 반 폭] 이어야 합니다')
        self.adjust_gap_m = require_positive(
            'adjust_gap_m', self.declare_parameter('adjust_gap_m', 0.05).value)
        self.adjust_max_distance_m = require_positive(
            'adjust_max_distance_m', self.declare_parameter('adjust_max_distance_m', 0.50).value)
        self.work_distance_m = require_positive(
            'work_distance_m', self.declare_parameter('work_distance_m', 0.80).value)
        self.base_approach_m = self.approach_radius_m
        self.cancel_event = threading.Event()
        self.body_check = False

    def move(self, mode: int, disk: Disk, distance_m: float,
             bounds: Optional[tuple] = None, hazards: tuple = ()) -> MotionResult:
        """메인 스레드에서 부른다. mode: NavigateToSpill 의 MODE_*, distance_m: 조정 목표 (m)."""
        operation = OPERATIONS[mode]
        if operation == 'approach':
            self.approach_radius_m = approach_radius(
                disk.radius, self.base_approach_m, self.footprint_radius_m, self.spill_margin_m,
                self.xy_tolerance_m)
            self.approach_max_distance_m = self.approach_radius_m + self.xy_tolerance_m
        else:
            self.radius_m = distance_m
            self.max_reach_m = distance_m + self.fine_tolerance_m
            self.max_adjustment_m = self.adjust_max_distance_m
        self.body_check = operation == 'adjust'
        self.spill_bounds = bounds
        self.target_disk = disk
        try:
            result = self.run_operation(operation, (disk.x, disk.y), hazards or (disk,))
        finally:
            self.spill_bounds = None
        if (self.cancel_event.is_set() and result.stopped
                and not self.clock_monitor.reset_detected):
            self.fault = False          # 요청한 취소 + 정지 확인: 고장이 아니다
        return result

    def interlock(self) -> None:
        """원본 검사에 취소 요청을 더한다 (이동 중 계속 불린다)."""
        if self.cancel_event.is_set():
            raise CancelRequested('취소 요청')
        super().interlock()

    def plan(self, p) -> bool:
        """접근 자리 후보 p 에 갈 수 있고, 거기서 청소 거리까지 다가갈 수도 있으면 True."""
        disk = self.target_disk
        if self.spill_bounds is not None:
            try:
                work = edge_reference(self.spill_bounds, p, self.work_distance_m).stop()
            except ValueError:
                return False
        else:
            ratio = self.work_distance_m / math.dist(p[:2], (disk.x, disk.y))
            work = (disk.x + (p[0] - disk.x) * ratio, disk.y + (p[1] - disk.y) * ratio)
        extra = self.fine_clearance_buffer_m + self.xy_tolerance_m     # 도착 오차까지 여유
        if not clear_segment(self.grid(), p, work, self.footprint_radius_m + extra):
            return False
        return super().plan(p)

    def clearance_problem(self, a, b, extra=0.0) -> Optional[str]:
        """접근은 원본(원) 검사. 거리 조정은 장애물만 원으로, 누출은 차체 사각형으로 검사한다."""
        if not self.body_check:
            return super().clearance_problem(a, b, extra)
        if not clear_segment(self.grid(), a, b, self.footprint_radius_m + extra):
            return 'Costmap obstacle/unknown/boundary'
        start = a if len(a) == 3 else (*a, self.pose()[2])
        gap = smallest_gap(start, b, self.disks, self.body_half_m)
        if gap < self.adjust_gap_m:
            return f'차체와 누출 간격 {gap:.3f} m < {self.adjust_gap_m:.3f} m'
        return None


@dataclass
class Job:
    """액션 스레드 → 메인 스레드로 넘기는 이동 하나."""

    mode: int
    disk: Disk
    distance_m: float
    bounds: Optional[tuple] = None
    hazards: tuple = ()
    done: threading.Event = field(default_factory=threading.Event)
    result: Optional[MotionResult] = None


class SpillApproachServer(Node):
    """액션을 받아 메인 스레드에 넘기고 결과를 돌려준다."""

    def __init__(self, navigation: SpillApproachNavigation) -> None:
        """navigation: 메인 스레드에서 도는 이동 노드."""
        super().__init__('spill_approach')
        self.navigation = navigation
        self.jobs: queue.Queue = queue.Queue()
        self.closing = threading.Event()
        self._busy = False
        self._lock = threading.Lock()
        group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self, NavigateToSpill, NAVIGATE_TO_SPILL_ACTION, execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=self._on_cancel, callback_group=group)
        self.create_service(Trigger, RESET_FAULT_SERVICE, self._on_reset, callback_group=group)
        self.get_logger().info(f'누출 앞 이동 준비: {NAVIGATE_TO_SPILL_ACTION}')

    def _on_goal(self, goal: NavigateToSpill.Goal) -> GoalResponse:
        with self._lock:
            if self._busy or self.closing.is_set():
                self.get_logger().warn(f'[incident={goal.incident_id}] 다른 이동 중이라 거절')
                return GoalResponse.REJECT
            self._busy = True
            self.navigation.cancel_event.clear()
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        self.navigation.cancel_event.set()
        return CancelResponse.ACCEPT

    def _on_reset(self, _request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            if self._busy:
                response.message = '이동 중에는 풀 수 없습니다'
            elif not self.navigation.stopped():
                response.message = '로봇이 멈춘 것을 확인하지 못했습니다 (odom 확인)'
            elif self.navigation.clock_monitor.reset_detected:
                response.message = '시뮬레이션 시계가 되감겼습니다. 노드를 다시 켜세요'
            else:
                self.navigation.fault = False
                response.success, response.message = True, '이동 잠금을 풀었습니다'
        self.get_logger().warn(f'이동 잠금 해제 요청: {response.message}')
        return response

    def _execute(self, goal_handle) -> NavigateToSpill.Result:
        goal = goal_handle.request
        label = f'[incident={goal.incident_id}][mode={goal.mode}]'
        result = NavigateToSpill.Result(distance_m=math.nan)
        try:
            goal_handle.publish_feedback(NavigateToSpill.Feedback(stage='PREPARING'))
            job = self._make_job(goal)
            self.get_logger().info(f'{label} START target={job.disk} hazards={len(job.hazards) or 1}')
            goal_handle.publish_feedback(NavigateToSpill.Feedback(stage='MOVING'))
            self.jobs.put(job)
            while not job.done.wait(WAIT_POLL_SEC):
                if self.closing.is_set() and not rclpy.ok():
                    raise ValueError('노드 종료')
            self._fill(result, job)
        except ValueError as error:
            result.message = str(error)
        finally:
            with self._lock:
                self._busy = False
        if result.success:
            self.get_logger().info(f'{label} {result.message}')
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            self.get_logger().warn(f'{label} 취소됨 (정지 확인={result.stopped})')
            goal_handle.canceled()
        else:
            self.get_logger().error(f'{label} 실패: {result.message} (정지 확인={result.stopped})')
            goal_handle.abort()
        return result

    @staticmethod
    def _make_job(goal: NavigateToSpill.Goal) -> Job:
        if goal.mode not in OPERATIONS:
            raise ValueError(f'[BAD_REQUEST] 모르는 이동 방식: {goal.mode}')
        if goal.header.frame_id not in ('', MAP_FRAME):
            raise ValueError(f'[BAD_REQUEST] regions 좌표는 {MAP_FRAME} 만 지원: '
                             f'{goal.header.frame_id}')
        adjust = goal.mode == NavigateToSpill.Goal.MODE_ADJUST
        if adjust and not (math.isfinite(goal.distance_m) and goal.distance_m > 0.0):
            raise ValueError(f'[BAD_REQUEST] 목표 거리가 잘못됨: {goal.distance_m}')
        boxes = [(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m) for r in goal.regions]
        bounds = bounds_from_regions(boxes)
        disk = disk_from_regions(boxes)
        targets = tuple((c.center_x_m, c.center_y_m, c.radius_m) for c in goal.target_circles)
        hazards = tuple((c.center_x_m, c.center_y_m, c.radius_m) for c in goal.hazard_circles)
        if any(not all(map(math.isfinite, c)) or c[2] <= 0 for c in targets + hazards):
            raise ValueError('[BAD_REQUEST] Invalid spill circle')
        if targets:
            bounds = circle_for_regions(boxes, targets)
            disk = Disk(*bounds)
        return Job(goal.mode, disk, goal.distance_m, bounds,
                   tuple(Disk(*c) for c in hazards))

    @staticmethod
    def _fill(result: NavigateToSpill.Result, job: Job) -> None:
        moved = job.result
        result.success, result.stopped = moved.success, moved.stopped
        result.message = moved.message
        if moved.actual_pose is not None:
            result.distance_m = math.dist(moved.actual_pose[:2], (job.disk.x, job.disk.y))
        if moved.success:
            result.message = f'누출 중심에서 {result.distance_m:.3f} m 앞에 정지'


def main(args=None) -> int:
    """메인 스레드: 이동. 다른 스레드: 액션 서버. Ctrl+C 때는 이동을 취소하고 정지를 확인한다."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    navigation = server = executor = thread = None
    exit_code = 0
    try:
        navigation = SpillApproachNavigation()
        server = SpillApproachServer(navigation)
        executor = MultiThreadedExecutor(num_threads=SERVER_THREADS)
        executor.add_node(server)
        thread = threading.Thread(target=_spin_server, args=(executor,), daemon=True)
        thread.start()
        while rclpy.ok():
            try:
                job = server.jobs.get_nowait()
            except queue.Empty:
                rclpy.spin_once(navigation, timeout_sec=IDLE_SPIN_SEC)
                continue
            # 이동 중 Ctrl+C 도 run_operation 이 받아 정지를 확인한 뒤 실패 결과를 돌려준다
            job.result = navigation.move(job.mode, job.disk, job.distance_m, job.bounds, job.hazards)
            job.done.set()
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError) as error:
        rclpy.logging.get_logger('spill_approach').fatal(f'시작 실패 또는 오류로 멈춤: {error}')
        exit_code = 1
    finally:
        if server is not None:
            server.closing.set()
        rclpy.try_shutdown()
        if thread is not None:
            thread.join(timeout=2.0)
    return exit_code


def _spin_server(executor: MultiThreadedExecutor) -> None:
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


if __name__ == '__main__':
    raise SystemExit(main())
