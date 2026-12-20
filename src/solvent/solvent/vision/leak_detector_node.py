"""
CV 누출 감지 노드: 카메라(CCTV 4대 + 로봇 카메라)마다 흰 탱크 주변에 새로 생긴 다른 색을 찾는다.

역할
    카메라 영상을 받아 leak_color_detector 로 판정하고, 결과를 **로그로** 남긴다.
    (지금은 로그만. publish_ui_topics:=true 로 켜면 프론트엔드용 토픽도 보낸다)

구독
    cameras.<id>.topic       sensor_msgs/Image          카메라별 영상 (qos: sensor data)
    robot_mask.<id>.topic    geometry_msgs/PoseStamped  로봇 위치 (map). 화면에서 로봇 자리를 빼고 본다

발행 (publish_ui_topics 가 true 일 때만)
    /leak_event                         std_msgs/String (JSON)  누출 확정 시 한 번
    /leak_detector/spill                solvent_interfaces/SpillDetection  확정된 바닥 누출의 범위.
                                        보이는 동안 spill_publish_period_sec 마다 (표면 누출은 범위가 없어 제외)
    /leak_detector/detections           std_msgs/String (JSON)  카메라별 처리 결과 (process_rate_hz)
    /leak_detector/<id>/snapshot        sensor_msgs/CompressedImage  분석한 프레임 (JPEG, 되감기용)

파라미터 (config/leak_detector.yaml)
    camera_ids
    cameras.<id>.{topic, name, mode, position_m, orientation_wxyz,
                  focal_length_mm, horizontal_aperture_mm}
    process_rate_hz, stale_sec, publish_ui_topics, snapshot_jpeg_quality, spill_publish_period_sec
    multi_camera_merge_distance_m  map 기준 이 거리(m) 안의 다른 CCTV 감지는 같은 event_id 로 병합
    status_log_period_sec  이 주기로 '누출=0/1' 한 줄 로그 (0 이면 끔)
    detector.* (LeakDetectorParams 와 같은 이름)
    robot_mask.{enabled, robot_ids, stale_sec, startup_wait_sec, margin_px},
    robot_mask.<id>.{topic, radius_m, height_m, forget_background, forward_offset_m, forward_yaw_offset_rad,
                     wait_at_start}
      forward_offset_m: 가림 원 중심을 위치에서 앞쪽으로 옮기는 거리 (m, 기본 0). 앞 방향 = pose yaw +
      forward_yaw_offset_rad. 지게차처럼 앞(포크·든 탱크)이 긴 로봇을 작은 원으로 가리려고 쓴다
      forget_background: true 면 가린 곳의 배경을 잊고 다시 보일 때 새로 배운다. 위치가 늘 오지 않아도 되는
      자리(지게차가 탱크를 들고 내리는 칸)에 쓴다: 시작할 때 기다리지 않고, 안 와도 경고하지 않는다
    watch_area  고정 카메라 감시 범위: 'tank_areas'(탱크 자리 둘레, 기본) | 'full_frame'(화면 전체)
    tank_areas.{centers_m, size_m, height_m, ring_m, names}  고정 카메라에서 볼 '탱크 자리 둘레 바닥'
    tank_surface.{enabled, body_size_m, body_z_m, exclude_names, max_width_px, pad_px,
                  min_region_px, confirm_sec, color_diff_threshold}
        탱크 몸통(벽·배출구)을 원본 해상도로 잘라 따로 감시 (크랙·밸브 누출을 빨리 잡기 위해).
        watch_area 가 'tank_areas' 일 때만 쓴다. 나머지 감지 기준은 detector.* 를 따른다.

안전
    이 노드는 로봇·밸브를 움직이지 않는다. 판단만 하고 알린다.
    영상이 stale_sec 이상 안 오면 그 카메라는 '감시 불가'로 로그를 남긴다 (조용히 넘어가지 않는다).
    로봇 위치가 끊기면 그 로봇은 가리지 않는다 (오탐이 나더라도 누출을 놓치지 않는 쪽).
"""
from dataclasses import fields
import math
import time
from typing import Optional

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from solvent.common.constants import (
    LEAK_DETECTIONS_TOPIC, LEAK_EVENT_TOPIC, LEAK_SNAPSHOT_TOPIC_FORMAT, MAP_FRAME,
    ROBOT_POSE_TOPIC_FORMAT, SPILL_DETECTION_TOPIC,
)
from solvent.common.geometry import quaternion_to_yaw
from solvent.common.node_runner import run_node
from solvent.common.payloads import leak_event, LEAK_STAGE_DETECTED
from solvent.common.ros_msgs import require_positive, to_json_string
from solvent.vision.leak_color_detector import (
    floor_bounds_from_contour, floor_point_from_pixel, LeakColorDetector, LeakDetectorParams,
    mask_bounding_box, region_in_frame, robot_ignore_mask, STATE_CANDIDATE, STATE_LEAK, STATE_OK,
    STATE_WARMING, tank_area_mask, tank_surface_labels,
)
from solvent.vision.leak_event_merger import MultiCameraLeakMerger
from solvent_interfaces.msg import SpillDetection, SpillRegion
from std_msgs.msg import String

STATE_STALE = 'stale'  # 영상이 안 옴 = 감시 불가
WATCH_TANK_AREAS = 'tank_areas'
WATCH_FULL_FRAME = 'full_frame'
ZONE_FLOOR = 'floor'        # 탱크 둘레 바닥 (화면을 working_width_px 로 줄여서 본다)
ZONE_SURFACE = 'surface'    # 탱크 몸통 표면 (잘라서 원본 해상도로 본다)
# 카메라 상태를 합칠 때의 우선순위: 더 위험하거나 덜 확실한 쪽을 보여준다
STATE_RANK = {STATE_OK: 0, STATE_WARMING: 1, STATE_CANDIDATE: 2, STATE_LEAK: 3}


class CameraChannel:
    """카메라 하나의 구독·감지 상태."""

    def __init__(self, camera_id: str, name: str, topic: str,
                 detector: LeakColorDetector, calibration: Optional[dict]):
        self.camera_id = camera_id
        self.name = name
        self.topic = topic
        self.detector = detector
        self.calibration = calibration
        self.latest: Optional[Image] = None
        self.latest_received_sec = 0.0
        self.processed_stamp = None
        self.state = STATE_WARMING
        # 확정된 누출은 영상이 끊겨도(stale) 사라지면 안 된다. 카메라가 '없어진 것'을 실제로 봤을 때만
        # (detector.confirmed_clear_sec > 0 일 때) 해제한다
        self.leak_confirmed = False
        self.reported_regions: set = set()   # 확정 로그를 이미 남긴 region id
        self.candidate_regions: set = set()  # 후보 로그를 이미 남긴 region id
        self.snapshot_pub = None
        self.watch_size = None               # 감시 영역을 만든 영상 크기 (바뀌면 다시 만든다)
        self.surface_detector: Optional[LeakColorDetector] = None
        self.surface_box = None              # 탱크 표면을 잘라낼 사각형 (x0, y0, x1, y1) px
        self.surface_labels = None           # 화면 픽셀별 탱크 번호 (0 = 탱크 아님)
        self.surface_size = None             # 위 두 값을 만든 영상 크기


class LeakDetectorNode(Node):
    """카메라별 CV 누출 감지. 결과는 로그(기본)와, 켜면 프론트엔드 토픽으로."""

    def __init__(self) -> None:
        super().__init__('leak_detector')
        self.bridge = CvBridge()
        self.declare_parameter('camera_ids', ['cctv1'])
        self.declare_parameter('process_rate_hz', 2.0)
        self.declare_parameter('stale_sec', 3.0)
        self.declare_parameter('publish_ui_topics', False)
        self.declare_parameter('snapshot_jpeg_quality', 70)
        self.declare_parameter('snapshot_width_px', 640)
        self.declare_parameter('status_log_period_sec', 1.0)
        self.spill_period_sec = require_positive(
            'spill_publish_period_sec',
            self.declare_parameter('spill_publish_period_sec', 1.0).value)
        merge_dist = float(self.declare_parameter('multi_camera_merge_distance_m', 1.2).value)
        try:
            self.merger = MultiCameraLeakMerger(
                merge_distance_m=merge_dist,
                floor_union_window_sec=max(2.0, self.spill_period_sec * 2.0))
        except ValueError as e:
            raise RuntimeError(f'multi_camera_merge_distance_m 오류: {e}') from e

        rate = self.get_parameter('process_rate_hz').value
        if not 0.2 <= rate <= 15.0:
            self.get_logger().error(f'process_rate_hz={rate} 는 0.2~15 범위가 아닙니다. 2.0 으로 실행합니다')
            rate = 2.0
        self.stale_sec = float(self.get_parameter('stale_sec').value)
        self.publish_ui = bool(self.get_parameter('publish_ui_topics').value)
        self.jpeg_quality = int(self.get_parameter('snapshot_jpeg_quality').value)
        self.snapshot_width = int(self.get_parameter('snapshot_width_px').value)

        self._setup_robot_mask()
        self._setup_tank_areas()
        self._setup_tank_surface()
        base = self._detector_params()
        self.channels: dict = {}
        for camera_id in self.get_parameter('camera_ids').value:
            self.channels[camera_id] = self._make_channel(camera_id, base)
        if not self.channels:
            raise RuntimeError('camera_ids 가 비어 있습니다')

        self.event_pub = None
        self.detections_pub = None
        self.spill_pub = None
        if self.publish_ui:
            self.event_pub = self.create_publisher(String, LEAK_EVENT_TOPIC, 10)
            self.detections_pub = self.create_publisher(String, LEAK_DETECTIONS_TOPIC, 10)
            self.spill_pub = self.create_publisher(SpillDetection, SPILL_DETECTION_TOPIC, 10)
        self.timer = self.create_timer(1.0 / rate, self._process)
        status_period = float(self.get_parameter('status_log_period_sec').value)
        self.status_timer = None
        if status_period > 0.0:
            self.status_timer = self.create_timer(status_period, self._log_status)
        self.get_logger().info(
            f'누출 감지 시작: 카메라 {len(self.channels)}대 ({", ".join(self.channels)}), {rate:.1f} Hz, '
            f'프론트엔드 토픽 {"켬" if self.publish_ui else "끔 (로그만)"}')

    # ── 설정 ────────────────────────────────────────────────
    def _setup_robot_mask(self) -> None:
        self.robot_mask_enabled = bool(self.declare_parameter('robot_mask.enabled', True).value)
        self.robot_stale_sec = float(self.declare_parameter('robot_mask.stale_sec', 1.0).value)
        self.robot_margin_px = int(self.declare_parameter('robot_mask.margin_px', 12).value)
        if self.robot_margin_px < 0:
            raise RuntimeError('robot_mask.margin_px 는 0 이상이어야 합니다')
        # 첫 위치를 기다리는 최대 시간 (s). 0 이면 기다리지 않는다
        self.robot_wait_sec = float(
            self.declare_parameter('robot_mask.startup_wait_sec', 0.0).value)
        self.robot_wait_until: Optional[float] = None
        self.robots: dict = {}
        if not self.robot_mask_enabled:
            self.get_logger().warn('로봇 가리기 꺼짐: 탱크 옆에 선 로봇이 누출로 잡힐 수 있습니다')
            return
        for robot_id in self.declare_parameter('robot_mask.robot_ids', ['master', 'lift']).value:
            p = f'robot_mask.{robot_id}'
            default_topic = ROBOT_POSE_TOPIC_FORMAT.format(robot_id=robot_id)
            topic = self.declare_parameter(f'{p}.topic', default_topic).value
            radius = float(self.declare_parameter(f'{p}.radius_m', 0.6).value)
            height = float(self.declare_parameter(f'{p}.height_m', 1.6).value)
            forget = bool(self.declare_parameter(f'{p}.forget_background', False).value)
            # False: 처음 위치를 기다리지 않는다. 움직일 때만 위치를 보내는 것(시연 배관)이 시작을 30 s 늦추지 않게
            wait_at_start = bool(self.declare_parameter(f'{p}.wait_at_start', True).value)
            offset = float(self.declare_parameter(f'{p}.forward_offset_m', 0.0).value)
            yaw_offset = float(self.declare_parameter(f'{p}.forward_yaw_offset_rad', 0.0).value)
            if not (math.isfinite(offset) and math.isfinite(yaw_offset)) or abs(offset) > radius:
                raise ValueError(f'{p}.forward_offset_m 은 유한하고 반경 이하여야 합니다: {offset}')
            self.robots[robot_id] = {'radius': radius, 'height': height, 'pose': None,
                                     'received': 0.0, 'stale_logged': False, 'forget': forget,
                                     'offset': offset, 'yaw_offset': yaw_offset,
                                     'wait_at_start': wait_at_start}
            self.create_subscription(PoseStamped, topic,
                                     lambda msg, r=robot_id: self._on_robot_pose(r, msg), 10)
            self.get_logger().info(
                f'[robot={robot_id}] 위치 구독: {topic} (반경 {radius} m, 높이 {height} m'
                f'{", 가린 자리 배경 다시 배움" if forget else ""})')

    def _setup_tank_areas(self) -> None:
        self.watch_area = str(self.declare_parameter('watch_area', WATCH_TANK_AREAS).value)
        if self.watch_area not in (WATCH_TANK_AREAS, WATCH_FULL_FRAME):
            # 잘못된 값으로 엉뚱한 곳을 보며 '이상 없음'을 내면 위험하므로 시작하지 않는다
            raise RuntimeError(f"watch_area='{self.watch_area}' 는 "
                               f"'{WATCH_TANK_AREAS}' 또는 '{WATCH_FULL_FRAME}' 이어야 합니다")
        if self.watch_area == WATCH_FULL_FRAME:
            self.get_logger().info('감시 범위: 화면 전체 (시작할 때 본 화면과 색이 달라지면 누출 후보)')
        flat = list(self.declare_parameter('tank_areas.centers_m', [0.0]).value)
        size = list(self.declare_parameter('tank_areas.size_m', [1.2, 1.0]).value)
        self.tank_height = float(self.declare_parameter('tank_areas.height_m', 1.27).value)
        self.tank_ring = float(self.declare_parameter('tank_areas.ring_m', 1.2).value)
        self.tank_areas = []
        if len(flat) >= 2 and len(flat) % 2 == 0 and len(size) == 2:
            self.tank_areas = [(flat[i], flat[i + 1], size[0], size[1])
                               for i in range(0, len(flat), 2)]
        names = [str(n) for n in self.declare_parameter('tank_areas.names', ['']).value]
        if len(names) != len(self.tank_areas):
            names = [f'#{i + 1}' for i in range(len(self.tank_areas))]
        self.tank_names = names
        if self.watch_area != WATCH_TANK_AREAS:
            return
        self.get_logger().info(
            f'탱크 자리 {len(self.tank_areas)}곳, 둘레 {self.tank_ring} m 를 고정 카메라에서 감시'
            if self.tank_areas else '탱크 자리 설정 없음 → 흰색 탱크 둘레로 감시')

    def _setup_tank_surface(self) -> None:
        p = 'tank_surface'
        self.surface_enabled = bool(self.declare_parameter(f'{p}.enabled', False).value)
        self.surface_max_width = int(self.declare_parameter(f'{p}.max_width_px', 1920).value)
        self.surface_pad = int(self.declare_parameter(f'{p}.pad_px', 12).value)
        body_size = [float(v) for v in
                     self.declare_parameter(f'{p}.body_size_m', [1.08, 0.78]).value]
        body_z = [float(v) for v in self.declare_parameter(f'{p}.body_z_m', [0.17, 1.0]).value]
        excluded = {str(n) for n in self.declare_parameter(f'{p}.exclude_names', ['']).value}
        self.surface_overrides = {
            'min_region_px': int(self.declare_parameter(f'{p}.min_region_px', 30).value),
            'confirm_sec': float(self.declare_parameter(f'{p}.confirm_sec', 2.0).value),
            'color_diff_threshold': float(
                self.declare_parameter(f'{p}.color_diff_threshold', 25.0).value),
        }
        if not self.surface_enabled:
            return
        if self.surface_max_width < 160:
            raise RuntimeError('tank_surface.max_width_px 는 160 이상이어야 합니다')
        if (len(body_size) != 2 or min(body_size) <= 0 or len(body_z) != 2
                or not 0 <= body_z[0] < body_z[1]):
            raise RuntimeError('tank_surface.body_size_m 는 [x, y] > 0, '
                               'body_z_m 는 [아래, 위] (0 <= 아래 < 위) 여야 합니다')
        self.surface_body_z = (body_z[0], body_z[1])
        # 빈 자리는 표면 감시에서 뺀다 (빈 공간에 로봇이 서면 '탱크 표면 변화'로 잡힌다)
        self.surface_tank_index = [i for i, name in enumerate(self.tank_names)
                                   if name not in excluded]
        self.surface_areas = [(self.tank_areas[i][0], self.tank_areas[i][1], *body_size)
                              for i in self.surface_tank_index]
        if self.watch_area != WATCH_TANK_AREAS or not self.surface_areas:
            # full_frame 은 이미 탱크 표면까지 보고 있어서 따로 볼 필요가 없다
            self.get_logger().info('탱크 표면 감시 꺼짐 (watch_area 가 tank_areas 일 때만 씀)')
            self.surface_enabled = False
            return
        self.get_logger().info(
            f'탱크 표면 감시 켬: 최대 {self.surface_max_width} px 로 잘라 봄, '
            f'후보 최소 {self.surface_overrides["min_region_px"]} px, '
            f'확정 {self.surface_overrides["confirm_sec"]:.1f}초')

    def _on_robot_pose(self, robot_id: str, msg: PoseStamped) -> None:
        r = self.robots[robot_id]
        q = msg.pose.orientation
        heading = quaternion_to_yaw(q.x, q.y, q.z, q.w) + r['yaw_offset']
        # 가림 원 중심 (forward_offset_m 0 이면 위치 그대로)
        r['pose'] = (msg.pose.position.x + r['offset'] * math.cos(heading),
                     msg.pose.position.y + r['offset'] * math.sin(heading))
        r['received'] = self._now()

    def _waiting_for_robot_pose(self, now: float) -> bool:
        """첫 로봇 위치가 오기 전이면 True. 로봇이 고정 카메라의 기준 화면에 들어가지 않게 한다."""
        missing = [robot_id for robot_id, r in self.robots.items()
                   if r['pose'] is None and not r['forget'] and r['wait_at_start']]
        if self.robot_wait_sec <= 0.0 or not missing:
            self.robot_wait_sec = 0.0      # 한 번 시작했으면 다시 기다리지 않는다
            return False
        if now <= 0.0:
            return True                    # /clock 이 아직 안 왔다
        if self.robot_wait_until is None:
            self.robot_wait_until = now + self.robot_wait_sec
            self.get_logger().info(f'로봇 위치를 기다리는 중 (최대 {self.robot_wait_sec:.0f}초): {missing}')
        if now < self.robot_wait_until:
            return True
        self.get_logger().warn(f'로봇 위치가 안 와서 가리지 않고 감시 시작 (오탐 가능): {missing}')
        self.robot_wait_sec = 0.0
        return False

    def _robot_boxes(self, now: float, forget_only: bool = False) -> list:
        """가릴 (x, y, 반경, 높이) 목록. forget_only: 배경을 다시 배울 자리(forget_background)만."""
        boxes = []
        for robot_id, r in self.robots.items():
            fresh = r['pose'] is not None and now - r['received'] <= self.robot_stale_sec
            if r['forget'] or forget_only:
                if fresh and (r['forget'] or not forget_only):
                    boxes.append((r['pose'][0], r['pose'][1], r['radius'], r['height']))
                continue
            if not fresh:
                if not r['stale_logged']:
                    self.get_logger().warn(
                        f'[robot={robot_id}] 위치가 {self.robot_stale_sec:.1f}초 넘게 안 옴 → '
                        f'이 로봇은 가리지 않음 (오탐 가능)')
                    r['stale_logged'] = True
                continue
            if r['stale_logged']:
                self.get_logger().info(f'[robot={robot_id}] 위치 다시 받음 → 가리기 재개')
                r['stale_logged'] = False
            boxes.append((r['pose'][0], r['pose'][1], r['radius'], r['height']))
        return boxes

    def _detector_params(self) -> LeakDetectorParams:
        defaults = LeakDetectorParams()
        values = {}
        for f in fields(LeakDetectorParams):
            if f.name == 'mode':
                continue
            default = getattr(defaults, f.name)
            if f.name == 'exclude_hue_ranges':
                # ROS 파라미터는 2차원 배열을 못 받으므로 [lo1, hi1, lo2, hi2, ...] 로 펼쳐서 받는다
                flat = self.declare_parameter(
                    'detector.exclude_hue_ranges', [v for r in default for v in r]).value
                values[f.name] = [[int(flat[i]), int(flat[i + 1])]
                                  for i in range(0, len(flat) - 1, 2)]
            else:
                values[f.name] = self.declare_parameter(f'detector.{f.name}', default).value
        return LeakDetectorParams(**values)

    def _make_channel(self, camera_id: str, base: LeakDetectorParams) -> CameraChannel:
        p = f'cameras.{camera_id}'
        topic = self.declare_parameter(f'{p}.topic', f'/{camera_id}/image_raw').value
        name = self.declare_parameter(f'{p}.name', camera_id).value
        mode = self.declare_parameter(f'{p}.mode', 'static').value
        position = list(self.declare_parameter(f'{p}.position_m', [0.0]).value)
        orientation = list(self.declare_parameter(f'{p}.orientation_wxyz', [0.0]).value)
        focal = float(self.declare_parameter(f'{p}.focal_length_mm', 18.0).value)
        aperture = float(self.declare_parameter(f'{p}.horizontal_aperture_mm', 36.0).value)
        params = LeakDetectorParams(**{**base.__dict__, 'mode': mode})
        try:
            detector = LeakColorDetector(params)
        except ValueError as e:
            raise RuntimeError(f'[cam={camera_id}] 감지 파라미터 오류: {e}') from e
        calibration = None
        if len(position) == 3 and len(orientation) == 4:
            calibration = {'position_m': position, 'orientation_wxyz': orientation,
                           'focal_length_mm': focal, 'horizontal_aperture_mm': aperture}
        channel = CameraChannel(camera_id, name, topic, detector, calibration)
        self.create_subscription(
            Image, topic, lambda msg, c=channel: self._on_image(c, msg), qos_profile_sensor_data)
        if self.publish_ui:
            channel.snapshot_pub = self.create_publisher(
                CompressedImage, LEAK_SNAPSHOT_TOPIC_FORMAT.format(camera_id=camera_id), 5)
        self.get_logger().info(
            f'[cam={camera_id}] {name} 구독: {topic} '
            f'(mode={mode}, 위치 추정 {"가능" if calibration else "없음"})')
        return channel

    # ── 콜백: 최신 프레임만 저장 (무거운 처리는 타이머에서) ────
    def _on_image(self, channel: CameraChannel, msg: Image) -> None:
        channel.latest = msg
        channel.latest_received_sec = self._now()

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ── 주기 처리 ───────────────────────────────────────────
    def _process(self) -> None:
        now = self._now()
        if self.robot_mask_enabled and self._waiting_for_robot_pose(now):
            return
        boxes = self._robot_boxes(now) if self.robot_mask_enabled else []
        forget_boxes = self._robot_boxes(now, forget_only=True) if self.robot_mask_enabled else []
        for c in self.channels.values():
            if c.latest is None or now - c.latest_received_sec > self.stale_sec:
                self._set_state(c, STATE_STALE)
                self._publish_detection(c, None, [])
                continue
            msg = c.latest
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if stamp == c.processed_stamp:
                continue  # 새 프레임 없음
            c.processed_stamp = stamp
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except CvBridgeError as e:
                self.get_logger().error(f'[cam={c.camera_id}] 영상 변환 실패 ({msg.encoding}): {e}',
                                        throttle_duration_sec=5.0)
                continue
            t = stamp[0] + stamp[1] * 1e-9 if stamp != (0, 0) else now
            if (c.watch_size != bgr.shape[:2] and c.detector.params.mode == 'static'
                    and self.watch_area == WATCH_FULL_FRAME):
                c.watch_size = bgr.shape[:2]
                c.detector.set_watch_area(np.full(bgr.shape[:2], 255, np.uint8))
            elif c.watch_size != bgr.shape[:2] and c.calibration and self.tank_areas:
                c.watch_size = bgr.shape[:2]
                c.detector.set_watch_area(tank_area_mask(
                    bgr.shape[1], bgr.shape[0], self.tank_areas, c.calibration,
                    self.tank_ring, self.tank_height))
            ignore = None
            if boxes and c.calibration:
                ignore = robot_ignore_mask(
                    bgr.shape[1], bgr.shape[0], boxes, c.calibration,
                    margin_px=self.robot_margin_px)
            forget = None
            if forget_boxes and c.calibration:
                forget = robot_ignore_mask(bgr.shape[1], bgr.shape[0], forget_boxes, c.calibration,
                                           margin_px=self.robot_margin_px)
            state, floor_regions = c.detector.update(bgr, t, ignore_mask=ignore, forget_mask=forget)
            regions = [(ZONE_FLOOR, r) for r in floor_regions]
            surface_state, surface_regions = self._update_surface(c, bgr, t, ignore)
            if surface_state is not None:
                state = max(state, surface_state, key=STATE_RANK.get)
                regions += [(ZONE_SURFACE, r) for r in surface_regions]
            self._set_state(c, state)
            self._log_regions(c, regions, t, bgr.shape)
            self._sync_merger(c, regions, t, bgr.shape)
            self._publish_detection(c, t, regions, bgr)
        self._publish_merged_spills()

    def _update_surface(self, c: CameraChannel, bgr: np.ndarray, t: float,
                        ignore: Optional[np.ndarray]) -> tuple:
        """탱크 표면 감지. (state, 전체 화면 좌표 regions), 이 카메라에서 안 쓰면 (None, [])."""
        if not (self.surface_enabled and c.calibration and c.detector.params.mode == 'static'):
            return None, []
        h, w = bgr.shape[:2]
        if c.surface_size != (h, w):
            c.surface_size = (h, w)
            self._setup_surface_detector(c, w, h)
        if c.surface_detector is None:
            return None, []
        x0, y0, x1, y1 = c.surface_box
        crop_ignore = ignore[y0:y1, x0:x1] if ignore is not None else None
        state, regions = c.surface_detector.update(bgr[y0:y1, x0:x1], t, ignore_mask=crop_ignore)
        return state, [region_in_frame(r, c.surface_box, w, h) for r in regions]

    def _setup_surface_detector(self, c: CameraChannel, w: int, h: int) -> None:
        labels = tank_surface_labels(w, h, self.surface_areas, c.calibration,
                                     self.surface_body_z[1], self.surface_body_z[0])
        box = mask_bounding_box(labels > 0, self.surface_pad)
        c.surface_detector, c.surface_box, c.surface_labels = None, None, None
        if box is None:
            self.get_logger().info(f'[cam={c.camera_id}] 화면에 탱크 표면 없음 → 표면 감시 안 함')
            return
        x0, y0, x1, y1 = box
        working = max(160, min(x1 - x0, self.surface_max_width))
        params = LeakDetectorParams(**{**c.detector.params.__dict__, **self.surface_overrides,
                                       'working_width_px': working})
        try:
            detector = LeakColorDetector(params)
        except ValueError as e:
            raise RuntimeError(f'[cam={c.camera_id}] 탱크 표면 감지 파라미터 오류: {e}') from e
        detector.set_watch_area(((labels[y0:y1, x0:x1] > 0) * 255).astype(np.uint8))
        c.surface_detector, c.surface_box, c.surface_labels = detector, box, labels
        visible = sorted({int(v) for v in np.unique(labels) if v})
        self.get_logger().info(
            f'[cam={c.camera_id}] 탱크 표면 감시: 탱크 {len(visible)}개 '
            f'({", ".join(self._surface_tank_name(v) for v in visible)}), '
            f'영역 {x1 - x0}x{y1 - y0} px → 폭 {working} px 로 분석')

    def _log_status(self) -> None:
        """
        한 줄 요약: 누출=1 은 어느 카메라든 누출 확정, 0 은 확정 없음.

        카메라별 값: 1 누출 확정(영상이 끊겨도 유지), 0 이상 없음(확인 중 포함),
        - 영상 없음/학습 중.
        """
        values = []
        leak = 0
        for camera_id, c in self.channels.items():
            if c.leak_confirmed:
                value = '1'
                leak = 1
            elif c.state in (STATE_OK, STATE_CANDIDATE):
                value = '0'
            else:
                value = '-'
            values.append(f'{camera_id}={value}')
        line = f'누출={leak} | ' + ' '.join(values)
        if leak:
            self.get_logger().error(line)
        else:
            self.get_logger().info(line)

    def _set_state(self, c: CameraChannel, state: str) -> None:
        if state == STATE_LEAK:
            c.leak_confirmed = True
        elif (state in (STATE_OK, STATE_CANDIDATE) and c.leak_confirmed
              and c.detector.params.confirmed_clear_sec > 0):
            c.leak_confirmed = False
            self.get_logger().warn(
                f'[cam={c.camera_id}] 누출 해제: '
                f'{c.detector.params.confirmed_clear_sec:.0f}초 넘게 안 보임 → 0')
        if state == c.state:
            return
        log = self.get_logger()
        text = {
            STATE_WARMING: '배경 학습 중',
            STATE_OK: '감시 중 (이상 없음)',
            STATE_CANDIDATE: '탱크 주변에 다른 색 발견 (확인 중)',
            STATE_LEAK: '누출 확정',
            STATE_STALE: f'영상 없음 {self.stale_sec:.0f}초 이상 → 감시 불가',
        }[state]
        msg = f'[cam={c.camera_id}] 상태 {c.state} → {state}: {text}'
        if state == STATE_STALE:
            log.warn(msg)
        elif state == STATE_LEAK:
            log.error(msg)
        else:
            log.info(msg)
        c.state = state

    def _log_regions(self, c: CameraChannel, regions: list, t: float, shape: tuple) -> None:
        """후보·확정 로그를 처음 한 번씩 남긴다. regions = [(zone, Region), ...] (전체 화면 비율)."""
        for zone, r in regions:
            key = (zone, r.region_id)
            where, where_text = self._describe_place(c, zone, r, shape)
            if not r.confirmed and key not in c.candidate_regions:
                c.candidate_regions.add(key)
                self.get_logger().warn(
                    f'[cam={c.camera_id}][region={zone}-{r.region_id}] 누출 후보: '
                    f'면적 {r.area_ratio * 100:.2f}%, {where_text}')
            if r.confirmed and key not in c.reported_regions:
                c.reported_regions.add(key)
                if r.first_seen_sec > 1e9:   # 실제 시계 시각
                    first = time.strftime('%H:%M:%S', time.localtime(r.first_seen_sec))
                else:                        # 시뮬레이션 시각 (시작 후 초)
                    first = f'{r.first_seen_sec:.1f}s'
                bounds = self._floor_bounds(c, zone, r, shape)
                source_key = (c.camera_id, zone, r.region_id)
                decision = self.merger.register_confirmed(
                    source_key, self._event_id(c, zone, r), where, bounds)
                if decision.is_new_event:
                    self.get_logger().error(
                        f'[cam={c.camera_id}][region={zone}-{r.region_id}] 누출 확정: '
                        f'처음 보인 시각 {first} ({t - r.first_seen_sec:.1f}초 전), '
                        f'면적 {r.area_ratio * 100:.2f}%, {where_text}')
                    self._publish_event(c, zone, r, where, bounds, decision.event_id)
                else:
                    dist_text = (f'거리 {decision.distance_m:.2f} m'
                                 if decision.distance_m is not None else '범위 겹침')
                    self.get_logger().info(
                        f'[cam={c.camera_id}][region={zone}-{r.region_id}] 기존 누출 '
                        f'[event={decision.event_id}]과 동일 위치 병합 ({dist_text}) '
                        f'→ 중복 /leak_event 생략 ({where_text})')

    def _surface_tank_name(self, label: int) -> str:
        """표면 라벨 번호(1부터) → 탱크 이름."""
        return self.tank_names[self.surface_tank_index[label - 1]]

    def _describe_place(self, c: CameraChannel, zone: str, r, shape: tuple) -> tuple:
        """((x, y) map 좌표 또는 None, 로그 문구)."""
        if zone == ZONE_SURFACE and c.surface_labels is not None:
            u, v = r.floor_center()
            h, w = shape[:2]
            label = int(c.surface_labels[min(int(v * h), h - 1), min(int(u * w), w - 1)])
            if label:
                cx, cy = self.surface_areas[label - 1][:2]
                name = self._surface_tank_name(label)
                return (cx, cy), f'탱크 {name} 표면 (탱크 위치 x={cx:.2f} y={cy:.2f} m)'
            return None, '탱크 표면 (어느 탱크인지 모름)'
        where = self._floor_position(c, r, shape)
        if where:
            return where, f'바닥 위치 추정 x={where[0]:.2f} y={where[1]:.2f} m'
        return None, '위치 추정 없음'

    def _floor_position(self, c: CameraChannel, r, shape: tuple) -> Optional[tuple]:
        if not c.calibration:
            return None
        u, v = r.floor_center()
        return floor_point_from_pixel(u, v, shape[1], shape[0], **c.calibration)

    def _floor_bounds(self, c: CameraChannel, zone: str, r, shape: tuple) -> Optional[tuple]:
        """바닥 누출의 map 사각형 (m). 표면 누출이거나 카메라 위치를 모르면 None."""
        if zone != ZONE_FLOOR or not c.calibration:
            return None
        return floor_bounds_from_contour(r.contour, shape[1], shape[0], c.calibration)

    @staticmethod
    def _event_id(c: CameraChannel, zone: str, r) -> str:
        return f'cv-{c.camera_id}-{zone}-{r.region_id}-{int(r.first_seen_sec)}'

    # ── 멀티-CCTV 병합 & 토픽 (publish_ui_topics 일 때만) ────
    def _sync_merger(self, c: CameraChannel, regions: list, t: float, shape: tuple) -> None:
        """이 카메라의 활성 확정 영역과 바닥 범위를 전역 병합기에 반영한다."""
        active_keys = {(c.camera_id, zone, r.region_id) for zone, r in regions if r.confirmed}
        for closed_id in self.merger.sync_camera_sources(c.camera_id, active_keys):
            self.get_logger().info(
                f'[event={closed_id}] 모든 카메라에서 누출 해제 → 활성 누출 목록에서 제거')
        for zone, r in regions:
            # 잠깐 가려져 이번 영상에 없는 누출은 옛 범위를 새 시각으로 보내지 않는다
            if zone != ZONE_FLOOR or not r.confirmed or r.last_seen_sec < t:
                continue
            source_key = (c.camera_id, zone, r.region_id)
            bounds = self._floor_bounds(c, zone, r, shape)
            if bounds is None:
                event_id = self.merger.event_id_for(source_key) or self._event_id(c, zone, r)
                self.get_logger().warn(f'[event={event_id}] 바닥 범위 계산 불가 → 범위를 보내지 않음',
                                       throttle_duration_sec=10.0)
                continue
            self.merger.update_floor_bounds(source_key, bounds, t, c.latest.header.stamp)

    def _publish_merged_spills(self) -> None:
        """이번 주기에 보인 확정 바닥 누출을 대표 event_id 로 합집합 발행한다."""
        if not self.spill_pub:
            return
        for spill in self.merger.due_spills(self.spill_period_sec):
            msg = SpillDetection(event_id=spill.event_id, camera_id=spill.camera_id,
                                 zone=ZONE_FLOOR)
            msg.header.stamp = spill.stamp_msg
            msg.header.frame_id = MAP_FRAME
            msg.regions = [SpillRegion(x_min_m=spill.bounds[0], y_min_m=spill.bounds[1],
                                       x_max_m=spill.bounds[2], y_max_m=spill.bounds[3])]
            self.spill_pub.publish(msg)

    def _publish_event(self, c: CameraChannel, zone: str, r, where: Optional[tuple],
                       bounds: Optional[tuple], event_id: Optional[str] = None) -> None:
        if not self.event_pub:
            return
        # 범위를 모르면 빈 목록. [[x_min, y_min, x_max, y_max]] map m
        regions = [list(bounds)] if bounds else []
        data = leak_event(
            event_id or self._event_id(c, zone, r), zone,
            LEAK_STAGE_DETECTED, 'cv', where[0] if where else None, where[1] if where else None,
            camera_id=c.camera_id, first_seen=r.first_seen_sec, bbox=list(r.bbox),
            regions=regions)
        self.event_pub.publish(to_json_string(data))

    def _publish_detection(self, c: CameraChannel, t: Optional[float], regions: list,
                           bgr=None) -> None:
        if not self.publish_ui:
            return
        data = {'camera_id': c.camera_id, 'stamp': t, 'state': c.state,
                'regions': [{**r.to_dict(), 'zone': zone} for zone, r in regions]}
        self.detections_pub.publish(to_json_string(data))
        if bgr is None or c.snapshot_pub is None or c.latest is None:
            return
        h, w = bgr.shape[:2]
        if w > self.snapshot_width:
            size = (self.snapshot_width, round(h * self.snapshot_width / w))
            bgr = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            self.get_logger().warn(f'[cam={c.camera_id}] JPEG 인코딩 실패', throttle_duration_sec=5.0)
            return
        snap = CompressedImage()
        snap.header = c.latest.header   # detections 의 stamp 와 같은 시각 → 프론트엔드가 둘을 짝짓는다
        snap.format = 'jpeg'
        snap.data = jpg.tobytes()
        c.snapshot_pub.publish(snap)


def main(args=None) -> None:
    # 설정 오류(RuntimeError/ValueError)면 fatal 로그를 남기고 감시를 시작하지 않는다
    run_node(LeakDetectorNode, args)
