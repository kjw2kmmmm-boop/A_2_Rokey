"""
손목 카메라(RealSense) 누출 확인 노드: 요청이 올 때만 영상을 받아 있음/없음/모름으로 답한다.

역할
    task_manager 가 팔을 내려다보는 자세로 멈춘 뒤 서비스를 부르면, 요청 이후에 찍힌 RGB·깊이 한 쌍으로
    지정한 바닥 구역에 누출이 있는지 판정한다. 청소 전 확인과 청소 후 확인에 같은 서비스를 쓴다.
    팔은 움직이지 않는다.

구독 (요청을 처리하는 동안만. 평소에는 영상을 받지 않아 통신량을 쓰지 않는다)
    color_topic   sensor_msgs/Image        RGB
    depth_topic   sensor_msgs/Image        깊이 (32FC1 m 또는 16UC1 mm), RGB 와 같은 크기·정합
    info_topic    sensor_msgs/CameraInfo   카메라 행렬
    /tf, /tf_static                        구역 프레임(map) ← 카메라 광학 프레임

서비스
    /vision/verify_area   solvent_interfaces/srv/VerifyArea

파라미터 (config/wrist_inspector.yaml)
    color_topic, depth_topic, info_topic, camera_frame, request_timeout_sec, sync_tolerance_sec,
    max_residual_m2, min_coverage, search_margin_m, floor_z_m, detector.* (FloorLeakParams 와 같은 이름)

안전
    영상·좌표가 없거나 오래됐으면 '없음'이 아니라 success=false, verdict=UNKNOWN 으로 답한다.
"""
from collections import deque
from dataclasses import dataclass, fields
import math
import time
from typing import Optional

from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from solvent.common.constants import MAP_FRAME, VERIFY_AREA_SERVICE
from solvent.common.geometry import quaternion_wxyz_to_matrix
from solvent.common.node_runner import run_node
from solvent.common.ros_msgs import require_positive
from solvent.vision.floor_leak_check import FloorLeakParams
from solvent.vision.spill_tracker import AreaVerdict, Box
from solvent.vision.wrist_verify import verify_area, VerifyOptions
from solvent_interfaces.msg import SpillRegion
from solvent_interfaces.srv import VerifyArea
from tf2_ros import Buffer, TransformException, TransformListener

POLL_PERIOD_SEC = 0.05      # 새 영상이 왔는지 확인하는 주기
FRAME_QUEUE = 10            # RGB·깊이 짝을 맞추려고 들고 있는 장 수
VERDICTS = {AreaVerdict.UNKNOWN: VerifyArea.Response.UNKNOWN,
            AreaVerdict.CLEAN: VerifyArea.Response.CLEAN,
            AreaVerdict.REMAIN: VerifyArea.Response.REMAIN}


@dataclass
class PendingRequest:
    """답을 기다리는 요청 하나."""

    label: str
    frame_id: str
    regions: tuple
    asked: Time             # 이보다 먼저 찍힌 영상은 쓰지 않는다
    deadline: float         # time.monotonic(). 시뮬레이션이 멈춰도 끝나야 하므로 실제 시간을 쓴다
    done: Future
    waiting_for: str = '영상'


def depth_to_meters(image: np.ndarray, encoding: str) -> np.ndarray:
    """깊이 영상 → float32 m. 모르는 형식이면 ValueError."""
    if encoding == '32FC1':
        return np.asarray(image, np.float32)
    if encoding in ('16UC1', 'mono16'):
        return np.asarray(image, np.float32) / 1000.0
    raise ValueError(f'지원하지 않는 깊이 형식: {encoding}')


class WristInspectorNode(Node):
    """요청받은 구역을 손목 카메라로 확인한다."""

    def __init__(self) -> None:
        """파라미터를 읽고 서비스를 연다. 값이 잘못되면 ValueError."""
        super().__init__('wrist_inspector')
        self.topics = {key: str(self.declare_parameter(f'{key}_topic', default).value)
                       for key, default in (('color', '/rgb'), ('depth', '/depth'),
                                            ('info', '/camera_info'))}
        self.camera_frame = str(self.declare_parameter('camera_frame', '').value)
        self.timeout_sec = require_positive(
            'request_timeout_sec', self.declare_parameter('request_timeout_sec', 5.0).value)
        self.sync_tolerance_sec = require_positive(
            'sync_tolerance_sec', self.declare_parameter('sync_tolerance_sec', 0.05).value)
        self.options = VerifyOptions(**{
            f.name: float(self.declare_parameter(f.name, f.default).value)
            for f in fields(VerifyOptions)})
        self.detector = self._detector_params()

        self.bridge = CvBridge()
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_subs: list = []
        self.color: deque = deque(maxlen=FRAME_QUEUE)
        self.depth: deque = deque(maxlen=FRAME_QUEUE)
        self.info: Optional[CameraInfo] = None
        self.pending: list = []
        # 답을 기다리는(await) 동안 기본 그룹을 잡고 있으면 영상 콜백과 _poll 이 막혀 영원히 끝나지 않는다
        self.create_service(VerifyArea, VERIFY_AREA_SERVICE, self._on_request,
                            callback_group=ReentrantCallbackGroup())
        # 시뮬레이션이 멈춰도 타임아웃이 동작하도록 실제 시간으로 돈다
        self.create_timer(POLL_PERIOD_SEC, self._poll,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'손목 카메라 확인 준비: {VERIFY_AREA_SERVICE} (요청이 오면 {self.topics["color"]}, '
            f'{self.topics["depth"]}, {self.topics["info"]} 구독)')

    def _detector_params(self) -> FloorLeakParams:
        values = {}
        default = FloorLeakParams()
        for f in fields(FloorLeakParams):
            value = getattr(default, f.name)
            if f.name == 'exclude_hue_ranges':
                flat = list(self.declare_parameter(
                    f'detector.{f.name}', [v for pair in value for v in pair]).value)
                if len(flat) % 2:
                    raise ValueError('detector.exclude_hue_ranges 는 [lo, hi, ...] 짝수 개여야 합니다')
                values[f.name] = [flat[i:i + 2] for i in range(0, len(flat), 2)]
            else:
                values[f.name] = self.declare_parameter(f'detector.{f.name}', value).value
        params = FloorLeakParams(**values)
        params.validate()
        return params

    # ── 서비스 ──────────────────────────────────────────────
    async def _on_request(self, request: VerifyArea.Request,
                          response: VerifyArea.Response) -> VerifyArea.Response:
        label = f'[incident={request.incident_id}][attempt={request.attempt}]'
        frame_id = request.header.frame_id or MAP_FRAME
        response.header.frame_id = frame_id
        try:
            regions = tuple(Box(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m)
                            for r in request.regions)
            if not regions:
                raise ValueError('확인할 구역(regions)이 비어 있습니다')
        except ValueError as error:
            return self._fail(response, label, f'잘못된 요청: {error}')
        pending = PendingRequest(label, frame_id, regions, self.get_clock().now(),
                                 time.monotonic() + self.timeout_sec, Future())
        self.pending.append(pending)
        self._open_camera()
        outcome = await pending.done       # _poll 이 결과나 실패 이유(str)를 넣는다
        if isinstance(outcome, str):
            return self._fail(response, label, outcome)
        result, stamp = outcome
        response.success = True
        response.header.stamp = stamp
        response.verdict = VERDICTS[result.verdict]
        response.remaining = [SpillRegion(x_min_m=b.x_min_m, y_min_m=b.y_min_m,
                                          x_max_m=b.x_max_m, y_max_m=b.y_max_m)
                              for b in result.remaining]
        response.residual_area_m2 = float(result.residual_area_m2)
        response.coverage = float(result.coverage)
        response.message = (f'{result.verdict.name}: 누출 {result.residual_area_m2:.4f} m², '
                            f'구역 {result.coverage * 100:.0f}% 관측')
        self.get_logger().info(f'{label} {response.message}')
        return response

    def _fail(self, response: VerifyArea.Response, label: str,
              reason: str) -> VerifyArea.Response:
        response.success = False
        response.verdict = VerifyArea.Response.UNKNOWN
        response.message = reason
        self.get_logger().error(f'{label} 확인 실패 (UNKNOWN): {reason}')
        return response

    # ── 영상 ────────────────────────────────────────────────
    def _open_camera(self) -> None:
        if self.camera_subs:
            return
        qos = qos_profile_sensor_data
        self.camera_subs = [
            self.create_subscription(Image, self.topics['color'], self._on_color, qos),
            self.create_subscription(Image, self.topics['depth'], self._on_depth, qos),
            self.create_subscription(CameraInfo, self.topics['info'], self._on_info, qos)]

    def _close_camera(self) -> None:
        for sub in self.camera_subs:
            self.destroy_subscription(sub)
        self.camera_subs = []
        self.color.clear()
        self.depth.clear()
        self.info = None

    def _on_color(self, msg: Image) -> None:
        self.color.append(msg)

    def _on_depth(self, msg: Image) -> None:
        self.depth.append(msg)

    def _on_info(self, msg: CameraInfo) -> None:
        self.info = msg

    def _frame_pair(self, after: Time) -> Optional[tuple]:
        """After 이후에 찍힌 가장 최근 (RGB, 깊이) 짝."""
        for color in reversed(self.color):
            stamp = Time.from_msg(color.header.stamp).nanoseconds
            if stamp <= after.nanoseconds:
                return None
            for depth in reversed(self.depth):
                gap = abs(Time.from_msg(depth.header.stamp).nanoseconds - stamp)
                if gap <= self.sync_tolerance_sec * 1e9:
                    return color, depth
        return None

    def _poll(self) -> None:
        """기다리는 요청마다: 새 영상·좌표가 갖춰지면 판정하고, 시간이 지나면 실패로 끝낸다."""
        for item in list(self.pending):
            outcome = self._try_verify(item)
            if outcome is None and time.monotonic() >= item.deadline:
                outcome = f'{self.timeout_sec:.1f}초 안에 준비되지 않음: {item.waiting_for}'
            if outcome is not None:
                self.pending.remove(item)
                item.done.set_result(outcome)
        if self.camera_subs and not self.pending:
            self._close_camera()

    def _try_verify(self, item: PendingRequest):
        """판정했으면 (VerifyResult, stamp), 못 하는 이유가 확실하면 str, 더 기다려야 하면 None."""
        if self.info is None:
            item.waiting_for = f'{self.topics["info"]} 수신 없음'
            return None
        pair = self._frame_pair(item.asked)
        if pair is None:
            item.waiting_for = (f'요청 이후에 찍힌 RGB·깊이 짝 없음 (받은 장 수 RGB {len(self.color)}, '
                                f'깊이 {len(self.depth)})')
            return None
        color, depth = pair
        camera_frame = self.camera_frame or color.header.frame_id
        try:
            found = self.tf_buffer.lookup_transform(item.frame_id, camera_frame,
                                                    Time.from_msg(color.header.stamp))
        except TransformException as error:
            item.waiting_for = f'좌표(TF {item.frame_id} ← {camera_frame}) 없음: {error}'
            return None
        k = np.array(self.info.k, float).reshape(3, 3)
        if (self.info.width, self.info.height) != (color.width, color.height):
            return (f'camera_info 크기 {self.info.width}x{self.info.height} 가 영상 '
                    f'{color.width}x{color.height} 와 다름')
        try:
            rgb = self.bridge.imgmsg_to_cv2(color, desired_encoding='rgb8')
            depth_m = depth_to_meters(self.bridge.imgmsg_to_cv2(depth, 'passthrough'),
                                      depth.encoding)
            result = verify_area(rgb, depth_m, k, self._matrix(found.transform), item.regions,
                                 self.options, self.detector)
        except (CvBridgeError, ValueError) as error:
            return f'영상 판정 불가: {error}'
        return result, color.header.stamp

    @staticmethod
    def _matrix(transform) -> np.ndarray:
        q, p = transform.rotation, transform.translation
        out = np.eye(4)
        norm = math.sqrt(q.w ** 2 + q.x ** 2 + q.y ** 2 + q.z ** 2) or 1.0
        out[:3, :3] = quaternion_wxyz_to_matrix((q.w / norm, q.x / norm, q.y / norm, q.z / norm))
        out[:3, 3] = (p.x, p.y, p.z)
        return out


def main(args=None) -> None:
    """노드를 실행한다."""
    run_node(WristInspectorNode, args)


if __name__ == '__main__':
    main()
