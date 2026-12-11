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
    /leak_detector/detections           std_msgs/String (JSON)  카메라별 처리 결과 (process_rate_hz)
    /leak_detector/<id>/snapshot        sensor_msgs/CompressedImage  분석한 프레임 (JPEG, 되감기용)

파라미터 (config/leak_detector.yaml)
    camera_ids
    cameras.<id>.{topic, name, mode, position_m, orientation_wxyz,
                  focal_length_mm, horizontal_aperture_mm}
    process_rate_hz, stale_sec, publish_ui_topics, snapshot_jpeg_quality
    status_log_period_sec  이 주기로 '누출=0/1' 한 줄 로그 (0 이면 끔)
    detector.* (LeakDetectorParams 와 같은 이름)
    robot_mask.{enabled, robot_ids, stale_sec}, robot_mask.<id>.{topic, radius_m, height_m}
    watch_area  고정 카메라 감시 범위: 'tank_areas'(탱크 자리 둘레, 기본) | 'full_frame'(화면 전체)
    tank_areas.{centers_m, size_m, height_m, ring_m}  고정 카메라에서 볼 '탱크 자리 둘레 바닥'

안전
    이 노드는 로봇·밸브를 움직이지 않는다. 판단만 하고 알린다.
    영상이 stale_sec 이상 안 오면 그 카메라는 '감시 불가'로 로그를 남긴다 (조용히 넘어가지 않는다).
    로봇 위치가 끊기면 그 로봇은 가리지 않는다 (오탐이 나더라도 누출을 놓치지 않는 쪽).
"""
from dataclasses import fields
import json
import time
from typing import Optional

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from solvent.common.constants import (
    LEAK_DETECTIONS_TOPIC, LEAK_EVENT_TOPIC, LEAK_SNAPSHOT_TOPIC_FORMAT,
)
from solvent.vision.leak_color_detector import (
    floor_point_from_pixel, LeakColorDetector, LeakDetectorParams, robot_ignore_mask,
    STATE_CANDIDATE, STATE_LEAK, STATE_OK, STATE_WARMING, tank_area_mask,
)
from std_msgs.msg import String

STATE_STALE = 'stale'  # 영상이 안 옴 = 감시 불가
WATCH_TANK_AREAS = 'tank_areas'
WATCH_FULL_FRAME = 'full_frame'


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
        base = self._detector_params()
        self.channels: dict = {}
        for camera_id in self.get_parameter('camera_ids').value:
            self.channels[camera_id] = self._make_channel(camera_id, base)
        if not self.channels:
            raise RuntimeError('camera_ids 가 비어 있습니다')

        self.event_pub = None
        self.detections_pub = None
        if self.publish_ui:
            self.event_pub = self.create_publisher(String, LEAK_EVENT_TOPIC, 10)
            self.detections_pub = self.create_publisher(String, LEAK_DETECTIONS_TOPIC, 10)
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
        self.robots: dict = {}
        if not self.robot_mask_enabled:
            self.get_logger().warn('로봇 가리기 꺼짐: 탱크 옆에 선 로봇이 누출로 잡힐 수 있습니다')
            return
        for robot_id in self.declare_parameter('robot_mask.robot_ids', ['master', 'lift']).value:
            p = f'robot_mask.{robot_id}'
            topic = self.declare_parameter(f'{p}.topic', f'/{robot_id}/robot_pose').value
            radius = float(self.declare_parameter(f'{p}.radius_m', 0.6).value)
            height = float(self.declare_parameter(f'{p}.height_m', 1.6).value)
            self.robots[robot_id] = {'radius': radius, 'height': height, 'pose': None,
                                     'received': 0.0, 'stale_logged': False}
            self.create_subscription(PoseStamped, topic,
                                     lambda msg, r=robot_id: self._on_robot_pose(r, msg), 10)
            self.get_logger().info(
                f'[robot={robot_id}] 위치 구독: {topic} (반경 {radius} m, 높이 {height} m)')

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
        if self.watch_area != WATCH_TANK_AREAS:
            return
        self.get_logger().info(
            f'탱크 자리 {len(self.tank_areas)}곳, 둘레 {self.tank_ring} m 를 고정 카메라에서 감시'
            if self.tank_areas else '탱크 자리 설정 없음 → 흰색 탱크 둘레로 감시')

    def _on_robot_pose(self, robot_id: str, msg: PoseStamped) -> None:
        r = self.robots[robot_id]
        r['pose'] = (msg.pose.position.x, msg.pose.position.y)
        r['received'] = self._now()

    def _robot_boxes(self, now: float) -> list:
        boxes = []
        for robot_id, r in self.robots.items():
            fresh = r['pose'] is not None and now - r['received'] <= self.robot_stale_sec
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
        boxes = self._robot_boxes(now) if self.robot_mask_enabled else []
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
                ignore = robot_ignore_mask(bgr.shape[1], bgr.shape[0], boxes, c.calibration)
            state, regions = c.detector.update(bgr, t, ignore_mask=ignore)
            self._set_state(c, state)
            self._log_regions(c, regions, t, bgr.shape)
            self._publish_detection(c, t, regions, bgr)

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
        for r in regions:
            where = self._floor_position(c, r, shape)
            where_text = f'바닥 위치 추정 x={where[0]:.2f} y={where[1]:.2f} m' if where else '위치 추정 없음'
            if not r.confirmed and r.region_id not in c.candidate_regions:
                c.candidate_regions.add(r.region_id)
                self.get_logger().warn(
                    f'[cam={c.camera_id}][region={r.region_id}] 누출 후보: '
                    f'면적 {r.area_ratio * 100:.2f}%, {where_text}')
            if r.confirmed and r.region_id not in c.reported_regions:
                c.reported_regions.add(r.region_id)
                if r.first_seen_sec > 1e9:   # 실제 시계 시각
                    first = time.strftime('%H:%M:%S', time.localtime(r.first_seen_sec))
                else:                        # 시뮬레이션 시각 (시작 후 초)
                    first = f'{r.first_seen_sec:.1f}s'
                self.get_logger().error(
                    f'[cam={c.camera_id}][region={r.region_id}] 누출 확정: 처음 보인 시각 {first} '
                    f'({t - r.first_seen_sec:.1f}초 전), 면적 {r.area_ratio * 100:.2f}%, {where_text}')
                self._publish_event(c, r, where)

    def _floor_position(self, c: CameraChannel, r, shape: tuple) -> Optional[tuple]:
        if not c.calibration:
            return None
        u, v = r.floor_center()
        return floor_point_from_pixel(u, v, shape[1], shape[0], **c.calibration)

    # ── 프론트엔드 토픽 (publish_ui_topics 일 때만) ─────────
    def _publish_event(self, c: CameraChannel, r, where: Optional[tuple]) -> None:
        if not self.event_pub:
            return
        data = {
            'event_id': f'cv-{c.camera_id}-{r.region_id}-{int(r.first_seen_sec)}',
            'stage': 'detected', 'source': 'cv', 'camera_id': c.camera_id, 'zone': '',
            'x': where[0] if where else None, 'y': where[1] if where else None,
            'first_seen': r.first_seen_sec, 'bbox': list(r.bbox),
        }
        self.event_pub.publish(String(data=json.dumps(data)))

    def _publish_detection(self, c: CameraChannel, t: Optional[float], regions: list,
                           bgr=None) -> None:
        if not self.publish_ui:
            return
        data = {'camera_id': c.camera_id, 'stamp': t, 'state': c.state,
                'regions': [r.to_dict() for r in regions]}
        self.detections_pub.publish(String(data=json.dumps(data)))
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
    rclpy.init(args=args)
    node = None
    try:
        node = LeakDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        # 설정 오류: 감시를 시작하지 않는다 (잘못된 값으로 조용히 도는 것보다 안전)
        if node is None:
            rclpy.logging.get_logger('leak_detector').fatal(str(e))
        else:
            node.get_logger().fatal(str(e))
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
