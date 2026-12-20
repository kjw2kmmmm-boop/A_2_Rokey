"""
두 도구 바닥 청소 경로 (Isaac 없이 numpy 만 사용): 오른쪽 습식 청소기 → 왼쪽 대걸레.

로봇이 이미 누출 앞에 멈춰 있다고 보고, 도구마다 아래 순서의 관절 경로를 만든다.
  거치 홈에서 집기 → 옆으로 빼기 → 몸체 밖으로 돌아 앞으로 → 세운 채 위에서 눌러 바닥에 붙이기
  → 앞뒤(위아래) 왕복: 밀면서 손잡이를 로봇 쪽으로 45° 까지 눕히고 당기면서 세운다 → 갈 때 경로를 거꾸로 밟아 반납
헤드는 볼 관절(SphericalJoint)로 꺾이므로 바닥에 평평하게 있고 손잡이만 기운다.

줄은 격자 경로(solvent.arm.grid_clean_plan.grid_path)를 90° 돌린 좌표로 불러 만든다: 원래는 옆으로 훑는다.
도구 치수는 ridgeback_m0609.usd 에서 읽은 값이다. 좌표는 모두 base_link (x 앞, y 왼쪽, z 위, m).
Isaac 실행은 two_tool_clean.py.
"""
from dataclasses import dataclass, field, replace
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from typing import Optional, Sequence

import numpy as np

from spill_physical_plan import Plan, Segment, _arc_points, _turn_stops

SOLVENT_SRC = Path(__file__).resolve().parents[2] / 'src' / 'solvent'
if SOLVENT_SRC.is_dir() and str(SOLVENT_SRC) not in sys.path:
    sys.path.insert(0, str(SOLVENT_SRC))

from solvent.arm import arm_self_collision as links  # noqa: E402,I100
from solvent.arm.grid_clean_plan import grid_path  # noqa: E402,I100
from solvent.arm.m0609_kinematics import ArmModel, make_pose, z_rotation  # noqa: E402,I100

ARM_AXIS_XY_M = np.array([0.3, 0.0])       # joint_1 축 (FixedJoint_Base_M0609)
ARM_PLANE_OFFSET_M = float(ArmModel(np.eye(4)).fk(np.zeros(6))[1, 3])     # 팔이 움직이는 평면이 축에서 벗어난 거리
IK_POS_TOL_M, IK_ROT_TOL_RAD = 2e-3, 0.02
MAX_JOINT_JUMP_RAD = 0.5                  # 이웃 경유점 사이 관절이 이보다 튀면 다른 팔 자세로 넘어간 것
MAX_CLOSE_RAD, CLOSE_POS_TOL_M = 0.3, 0.004    # 왕복 뒤 제자리에서 되돌릴 수 있는 관절 차이, 그동안 손이 벗어나도 되는 거리
ALIGN_STEP = '거치 홈에 맞추기'           # 이 구간에서 실제 도구 위치를 재서 손을 옮긴다
SAMPLE_SEC = 1.0 / 120.0                  # 계획한 관절값의 시간 간격
MAX_LEAVE_RAD = 0.3                       # 출발 자세가 좁을 때 이만큼 움직이기 전에 정상 틈이 돼야 한다
HOME_Q = (0.0, -1.571, 2.007, 0.0, 1.309, 0.0)     # amr_control.yaml home_joints_rad

# 몸체(상부 하우징) 상자들 (최소, 최대). 도구가 들어가는 양옆 홈은 비워 두고, 깎인 모서리는 채워 안전 쪽으로 본다
BODY_BOXES = np.array([
    [(-0.471, -0.255, 0.0), (0.462, 0.225, 0.716)],
    [(0.051, 0.225, 0.0), (0.462, 0.395, 0.716)],
    [(-0.471, 0.225, 0.0), (-0.219, 0.395, 0.716)],
    [(0.066, -0.395, 0.0), (0.462, -0.255, 0.716)],
    [(-0.471, -0.395, 0.0), (-0.234, -0.255, 0.716)],
    [(0.148, -0.438, 0.522), (0.204, -0.395, 0.578)],    # 오른쪽 옆 돌기
    [(-0.471, -0.395, 0.0), (0.462, 0.395, 0.306)],      # 도구가 놓이는 선반 아래 (마지막: ABOVE_SHELF)
])
# 청소 요청(arm_control_node)이 쓴 헤드 앞뒤·옆 크기와 여유. clean_area.yaml 과 같다 (시험이 확인한다)
REQUEST_HEAD_M, REQUEST_MARGIN_M = (0.24, 0.07), 0.03
GRID_CELL_M = 0.02
KEEP_STEPS = (1.0, 0.85, 0.70)            # 한 자리에서 다 못 닦을 때 줄여 보는 비율
ABOVE_SHELF = BODY_BOXES[:-1]             # 거치대에서 곧게 드는 동안: 선반에 닿아 있는 것은 정상


@dataclass(frozen=True)
class CleaningTool:
    """거치대에 꽂힌 도구 하나. 원점은 볼 관절, 손잡이 프레임은 세웠을 때 base_link 와 나란하다."""

    name: str                      # 'wet_extractor' | 'mop'
    label: str
    side: float                    # 거치된 쪽: -1 오른쪽(y<0), +1 왼쪽
    ball_rest_m: tuple             # 거치 상태 볼 위치 (base_link)
    grip_from_ball_m: tuple        # 볼 → 잡는 블록 가운데 (손잡이 프레임)
    ball_height_m: float           # 헤드 밑면 → 볼
    head_size_m: tuple             # 거치 상태의 x, y 크기, 높이
    head_from_ball_xy_m: tuple     # 볼 → 헤드 가운데
    stroke_yaws_deg: tuple         # 청소 때 헤드가 거치 상태에서 돌아간 각 후보 (넓은 쪽이 옆을 보게)
    grip_block_m: tuple            # 잡는 블록 크기 x, y(조가 무는 방향), z
    lane_step_m: float             # 줄 간격 최대값 (헤드 옆 폭보다 작아야 겹친다)
    shaft_radius_m: float = 0.023
    bump_m: tuple = ()             # 손잡이 옆으로 튀어나온 끝점들 (손잡이 프레임)

    def stroke_head_m(self) -> tuple:
        """청소할 때 헤드 크기 (앞뒤, 옆)."""
        x, y = self.head_size_m[:2]
        return (y, x) if abs(self.stroke_yaws_deg[0]) == 90 else (x, y)

    @property
    def length_m(self) -> float:
        """헤드 밑면 → 잡는 곳 (세웠을 때)."""
        return self.ball_height_m + self.grip_from_ball_m[2]


# 청소기는 -90° 로만 돌려 쓴다: 호스를 끼울 꼭지(bump_m)가 눕혔을 때 로봇 쪽 아래를 본다 (+90° 면 위를 본다)
WET_EXTRACTOR = CleaningTool(
    'wet_extractor', '오른쪽 습식 청소기', -1.0, (-0.0850, -0.3322, 0.4520), (0.0, 0.0061, 0.4537), 0.1460,
    (0.248, 0.074, 0.148), (0.0005, 0.0079), (-90.0,), (0.045, 0.030, 0.035), 0.18,
    bump_m=((0.022, -0.045, 0.053), (-0.022, -0.045, 0.053), (0.022, -0.045, 0.096), (-0.022, -0.045, 0.096)))
MOP = CleaningTool(
    'mop', '왼쪽 대걸레', 1.0, (-0.0861, 0.3103, 0.3758), (0.0012, 0.0002, 0.5366), 0.0632,
    (0.120, 0.120, 0.078), (0.0021, 0.0001), (0.0, 90.0, -90.0, 180.0), (0.045, 0.030, 0.035), 0.10)
TOOL_ORDER = (WET_EXTRACTOR, MOP)         # 오른쪽 먼저, 왼쪽으로 마무리


@dataclass
class TwoToolParams:
    """동작 설정. 길이 m, 각도 deg, 시간 s."""

    floor_z_m: float = -0.0376            # base_link 기준 바닥 (실행할 때 씬에서 다시 잰다)
    # link_6 → 잡는 점. RG2 가 30 mm 블록을 물면 손가락이 link_6 아래 170~230 mm 에 온다 (Isaac 에서 잰 값).
    # 0.19 면 손끝이 블록 밑 고리에 걸려 0.205 로 했다
    tcp_offset_m: float = 0.205
    # 볼의 앞뒤 거리 x(m) → 손잡이 기울기(deg, 0 = 세움). 밀수록 눕고 당길수록 선다. 가까이서 더 눕히면 손목이 몸체에
    # 닿고, 멀리서 덜 눕히면 팔이 안 닿는다. 거리별로 되는 각도를 재서 최대값보다 조금 안쪽으로 잡았다
    tilt_by_x: tuple = ((0.60, 0.0), (0.70, 7.0), (0.85, 18.0), (1.05, 28.0), (1.10, 33.0), (1.20, 45.0))
    tilt_blend_m: float = 0.08            # 기울기 표의 꺾이는 곳을 이 폭으로 둥글린다 (기울이는 속도가 튀지 않게)
    far_x_m: float = 1.54                 # 45° 로 헤드를 밀 수 있는 가장 먼 거리
    press_x_m: float = 0.98               # 세워서 누르는 곳. 세운 자세는 팔이 x 1.0 부근까지만 닿는다
    press_depth_m: float = 0.002          # 바닥보다 이만큼 아래를 목표로 해 누른다
    press_sec: float = 0.4                # 눌러서 멈추는 시간
    passes_per_lane: int = 2              # 한 줄에서 밀고 당기는 횟수 (2 = 한 번 왕복)
    area_margin_m: float = 0.03           # 누출보다 더 닦는 여유
    stroke_speed_mps: float = 0.28        # 속도·가속도는 모두 최고값
    carry_speed_mps: float = 0.35
    max_accel_mps2: float = 0.5
    tilt_rate_deg_s: float = 45.0
    joint_speed_rad_s: float = 1.1
    joint_accel_rad_s2: float = 3.5
    blend_sec: float = 0.15               # 가속도가 바뀌는 데 걸리는 시간 (덜컥거림 방지)
    approach_m: float = 0.13              # 잡기 전 손잡이 위 높이
    lift_m: float = 0.04                  # 거치대 턱(2 cm)을 넘는 높이
    side_gap_m: float = 0.03              # 옆으로 뺐을 때 헤드와 몸체 사이
    dock_speed_mps: float = 0.08          # 거치 홈을 드나드는 속도 (손잡이와 걸이 사이가 좁다)
    dock_align_sec: float = 0.8           # 홈에 넣기 전 멈춰서 어긋난 만큼 맞추는 시간
    hover_m: float = 0.10                 # 들고 돌 때 헤드 밑면 높이 (바닥에서)
    grip_sec: float = 1.0
    step_m: float = 0.02                  # 경유점 간격
    step_deg: float = 3.0
    min_clearance_m: float = 0.005        # 팔·도구와 몸체·바닥·다른 도구 사이 최소 틈


@dataclass
class ToolSegment(Segment):
    """경로 한 구간 + 어느 도구를 쓰는지."""

    tool: str = ''
    tips: Optional[np.ndarray] = field(default=None, repr=False)     # (N, 5) 볼 xyz, yaw, tilt. 관절 이동이면 없음


# ── 줄 만들기 ──────────────────────────────────────────────
def up_down_lanes(grid, boxes, base_in_map: np.ndarray, tool: CleaningTool, margin_m: float) -> list:
    """
    측정한 격자를 덮는 앞뒤 줄 [(y, x_가까운 끝, x_먼 끝)] (base_link, 헤드 가운데).

    grid_path 는 옆으로 훑는 줄을 만든다. 90° 돌린 프레임을 넘기면 그 프레임의 옆 = 로봇의 앞뒤가 된다.
    """
    depth, width = tool.stroke_head_m()
    turned = z_rotation(math.pi / 2)
    points, _ = grid_path(grid, boxes, np.asarray(base_in_map, float) @ turned, head_length_m=width,
                          head_width_m=depth, sweep_step_m=tool.lane_step_m, margin_m=margin_m)
    xy = (np.column_stack([points, np.zeros(len(points)), np.ones(len(points))]) @ turned.T)[:, :2]
    lanes = [(float(a[1]), float(min(a[0], b[0])), float(max(a[0], b[0]))) for a, b in zip(xy[::2], xy[1::2])]
    return sorted(lanes)


def wet_grid(area: Sequence[float], waypoints: Optional[Sequence[tuple]] = None) -> SimpleNamespace:
    """
    arm_control_node 의 청소 요청에서 닦을 격자(base_link)를 되살린다.

    waypoints: grid_path 결과. 옆으로 훑는 줄마다 (x, y) 두 점이고, 줄은 앞뒤로 나란하다. 없으면 area 사각형.
    area: 같은 헤드의 가운데가 지나갈 범위 [x_min, y_min, x_max, y_max]. 둘 다 헤드 크기와 여유를 되돌려 젖은 범위로 만든다.
    """
    grow_x = REQUEST_HEAD_M[0] / 2 - REQUEST_MARGIN_M
    grow_y = REQUEST_HEAD_M[1] / 2 - REQUEST_MARGIN_M
    if waypoints:
        if len(waypoints) % 2:
            raise ValueError('줄마다 두 점이 필요합니다')
        rows = sorted((a[0], min(a[1], b[1]), max(a[1], b[1])) for a, b in zip(waypoints[::2], waypoints[1::2]))
        cuts = [(a[0] + b[0]) / 2 for a, b in zip(rows[:-1], rows[1:])]
        edges = [rows[0][0] - grow_x, *cuts, rows[-1][0] + grow_x]
        boxes = [(x0, low - grow_y, x1, high + grow_y) for x0, x1, (_, low, high) in zip(edges, edges[1:], rows)]
    else:
        boxes = [(area[0] - grow_x, area[1] - grow_y, area[2] + grow_x, area[3] + grow_y)]
    boxes = np.array(boxes, float)
    low, high = boxes[:, :2].min(axis=0), boxes[:, 2:].max(axis=0)
    xs, ys = (np.linspace(a, b, max(math.ceil((b - a) / GRID_CELL_M), 1) + 1) for a, b in zip(low, high))
    x, y = np.meshgrid((xs[:-1] + xs[1:]) / 2, (ys[:-1] + ys[1:]) / 2)
    wet = np.zeros(x.shape, bool)
    for x0, y0, x1, y1 in boxes:
        wet |= (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
    return SimpleNamespace(x_edges_m=xs, y_edges_m=ys, width=len(xs) - 1, height=len(ys) - 1,
                           data=wet.astype(int).ravel(), header=SimpleNamespace(frame_id='map'))


def grid_lanes(grid, tool: CleaningTool, p: 'TwoToolParams', keep: float = 1.0) -> list:
    """격자의 가운데 keep 비율(가로·세로)을 닦는 줄. grid 는 base_link 기준."""
    box = []
    for edges in (grid.x_edges_m, grid.y_edges_m):
        middle, half = (edges[0] + edges[-1]) / 2, (edges[-1] - edges[0]) / 2 * keep
        box.append((middle - half, middle + half))
    (x0, x1), (y0, y1) = box
    return up_down_lanes(grid, [(x0, y0, x1, y1)], np.eye(4), tool, p.area_margin_m)


def plan_reachable(model: ArmModel, p: 'TwoToolParams', grid, start_q, tools=None) -> tuple:
    """
    닦을 수 있는 만큼의 경로 (Plan, 검사 결과들, 닦는 비율).

    tools: 쓸 도구 (기본 TOOL_ORDER 두 개, 하나만 주면 그 도구만 쓴다).

    전체가 안 되면 KEEP_STEPS 만큼 가운데만 남겨 다시 계산한다. 남은 자리는 카메라 재확인 뒤 다음 회차가 닦는다.
    """
    reason = None
    for keep in KEEP_STEPS:
        chosen = tuple(tools) if tools else TOOL_ORDER
        lanes = {tool.name: grid_lanes(grid, tool, p, keep) for tool in chosen}
        try:
            extra = (chosen,) if tools else ()       # 도구를 안 정했으면 예전 호출 그대로
            plan, reports = plan_two_tool_cleaning(model, p, lanes, start_q, *extra)
            return plan, reports, keep
        except RuntimeError as error:
            reason = reason or error
            print(f'[두 도구] 범위 {keep * 100:.0f}% 로는 경로가 없음: {error}')
    raise RuntimeError(f'이 자리에서는 닦을 수 없습니다: {reason}')


def lane_points(lanes: Sequence[tuple], passes: int) -> list:
    """줄들을 가까운 끝에서 시작해 passes 번씩 오가는 (x, y) 경유점."""
    if passes < 1:
        raise ValueError(f'passes_per_lane 은 1 이상: {passes}')
    points, at_near = [], True
    for y, near, far in lanes:
        points.append((near if at_near else far, y))
        for _ in range(passes):
            at_near = not at_near
            points.append((near if at_near else far, y))
    return points


def tilt_at(x_m: float, p: TwoToolParams) -> float:
    """볼의 앞뒤 거리 x 에서 손잡이 기울기(rad). 표를 tilt_blend_m 폭으로 평균 내 꺾이는 곳을 없앤다."""
    table = np.array(p.tilt_by_x)
    near = x_m + np.linspace(-0.5, 0.5, 17) * p.tilt_blend_m
    return math.radians(float(np.interp(near, table[:, 0], table[:, 1]).mean()))


def tilted_path(points: Sequence[tuple], p: TwoToolParams) -> list:
    """볼 (x, y) 경유점을 step_m 간격으로 잇고 기울기(rad)를 붙인다."""
    out = [(*points[0], tilt_at(points[0][0], p))]
    for a, b in zip(points[:-1], points[1:]):
        n = max(math.ceil(math.dist(a, b) / p.step_m - 1e-9), 1)
        for k in range(1, n + 1):
            x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
            out.append((x, y, tilt_at(x, p)))
    return out


def stand_distance_m(diameter_m: float, p: TwoToolParams) -> float:
    """지름 diameter_m 누출을 닦으려면 누출 중심이 base_link 앞 몇 m 에 와야 하는지. 멀수록 45° 로 닦는 구간이 길다."""
    thin = min(tool.stroke_head_m()[0] for tool in TOOL_ORDER)
    half = diameter_m / 2 + p.area_margin_m - thin / 2
    center = p.far_x_m - half
    if center - half < p.tilt_by_x[0][0]:
        raise ValueError(f'지름 {diameter_m:.2f} m 는 한 자리에서 닦을 수 없습니다')
    return center


# ── 자세 ───────────────────────────────────────────────────
def lean_azimuth_rad(tool: CleaningTool, tip: Sequence[float]) -> float:
    """
    손잡이를 눕힐 때 손잡이 밑동에서 본 바깥 방향 (팔 축 → 도구). 위쪽 끝은 그 반대, 팔 쪽으로 눕는다.

    세움 → 45° 사이에 joint_5 가 0 을 지난다 (손목 특이 자세). 손잡이가 팔이 움직이는 평면 안에서 누우면
    joint_4·6 이 돌지 않고 매끈하게 지나가지만, 똑바로 앞뒤로만 눕히면 옆 줄에서 순간 반 바퀴를 돌아야 한다.
    """
    grip = z_rotation(tip[3])[:2, :2] @ np.array(tool.grip_from_ball_m[:2])
    ray = np.asarray(tip[:2], float) + grip - ARM_AXIS_XY_M
    return math.atan2(ray[1], ray[0]) - math.asin(ARM_PLANE_OFFSET_M / float(np.linalg.norm(ray)))


def handle_rotation(yaw_rad: float, tilt_rad: float, azimuth_rad: float) -> np.ndarray:
    """손잡이 자세: 세운 채 yaw 만큼 돌리고, 위쪽 끝을 azimuth 반대쪽으로 tilt 만큼 눕힌다."""
    c, s = math.cos(tilt_rad), math.sin(tilt_rad)
    lean = np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])
    return (z_rotation(azimuth_rad)[:3, :3] @ lean @ z_rotation(yaw_rad - azimuth_rad)[:3, :3])


def camera_out_deg(yaw_deg: float) -> float:
    """헤드를 yaw_deg 돌려 청소할 때 손목 카메라가 손의 바깥쪽(누출 쪽)에 오는 손 방향. 청소 전 확인 자세와 같다."""
    return (90.0 - yaw_deg + 180.0) % 360.0 - 180.0


def jaw_width_m(tool: CleaningTool, hand_deg: float) -> float:
    """손을 hand_deg 로 돌려 잡을 때 두 손가락 사이에 들어오는 블록 폭."""
    return tool.grip_block_m[1] if abs(math.sin(math.radians(hand_deg))) > 0.5 else tool.grip_block_m[0]


def tcp_in_handle(tool: CleaningTool, hand_deg: float) -> np.ndarray:
    """손잡이 프레임에서 TCP: z 는 손잡이를 따라 아래, x(조 방향)는 손잡이 x 축에서 hand_deg 돌아간 쪽 (90° 단위)."""
    angle = math.radians(hand_deg)
    z, x = np.array([0.0, 0.0, -1.0]), np.array([math.cos(angle), math.sin(angle), 0.0])
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    pose[:3, 3] = tool.grip_from_ball_m
    return pose


def handle_pose(tool: CleaningTool, tip: Sequence[float]) -> np.ndarray:
    """(볼 xyz, yaw rad, tilt rad) → 손잡이 4x4."""
    pose = np.eye(4)
    pose[:3, :3] = handle_rotation(tip[3], tip[4], lean_azimuth_rad(tool, tip))
    pose[:3, 3] = tip[:3]
    return pose


def head_center(tool: CleaningTool, tip: Sequence[float]) -> np.ndarray:
    """헤드 밑면 가운데 (base_link). 헤드는 늘 평평하고 손잡이의 yaw 만 따라간다."""
    offset = z_rotation(tip[3])[:3, :3] @ np.array([*tool.head_from_ball_xy_m, -tool.ball_height_m])
    return np.asarray(tip[:3], float) + offset


def interpolate_tips(tips: Sequence, step_m: float, step_rad: float) -> tuple:
    """경유 자세를 촘촘히 잇는다. 반환: (처음을 포함한 (N, 5), 원래 경유점의 번호들)."""
    tips = np.asarray(tips, float)
    out, marks = [tips[0]], []
    for a, b in zip(tips[:-1], tips[1:]):
        n = max(math.ceil(np.linalg.norm(b[:3] - a[:3]) / step_m - 1e-9),
                math.ceil(np.abs(b[3:] - a[3:]).max() / step_rad - 1e-9), 1)
        out.extend(a + (b - a) * k / n for k in range(1, n + 1))
        marks.append(len(out) - 1)
    return np.array(out), marks


# ── 간격 검사 ──────────────────────────────────────────────
def box_distance(points: np.ndarray, boxes: np.ndarray = BODY_BOXES) -> np.ndarray:
    """점들에서 가장 가까운 상자까지 거리 (m). 안에 있으면 음수(파고든 깊이)."""
    low, high = boxes[:, 0][:, None], boxes[:, 1][:, None]
    outside = np.maximum(low - points, points - high)                      # (상자, 점, 3)
    distance = np.linalg.norm(np.maximum(outside, 0.0), axis=2) + np.minimum(outside.max(axis=2), 0.0)
    return distance.min(axis=0)


def arm_capsules(model: ArmModel, q) -> tuple:
    """팔·그리퍼 캡슐의 (링크 번호, 시작점, 끝점, 반지름). base_link 기준."""
    frames = np.array(model.link_frames(q))[links._FRAMES]
    starts = np.einsum('nij,nj->ni', frames[:, :3, :3], links._STARTS) + frames[:, :3, 3]
    ends = np.einsum('nij,nj->ni', frames[:, :3, :3], links._ENDS) + frames[:, :3, 3]
    return links._LINKS, starts, ends, links._RADII


def handle_segment(tool: CleaningTool, pose: np.ndarray) -> tuple:
    """손잡이 중심선 양 끝 (볼 ~ 블록 위 끝)."""
    top = np.array([*tool.grip_from_ball_m[:2], tool.grip_from_ball_m[2] + tool.grip_block_m[2] / 2, 1.0])
    return pose[:3, 3], (pose @ top)[:3]


def held_tool_points(tool: CleaningTool, tip) -> tuple:
    """든 도구의 검사 점과 반지름: 손잡이 중심선 + 헤드 상자 모서리·변 가운데."""
    a, b = handle_segment(tool, handle_pose(tool, tip))
    shaft = a + (b - a) * np.linspace(0.0, 1.0, 15)[:, None]
    hx, hy, hz = tool.head_size_m
    corners = np.array([(x * hx / 2, y * hy / 2, z) for x in (-1, 0, 1) for y in (-1, 0, 1)
                        for z in (0.0, min(hz, tool.ball_height_m))])
    head = corners @ z_rotation(tip[3])[:3, :3].T + head_center(tool, tip)
    if tool.bump_m:
        pose = handle_pose(tool, tip)
        head = np.vstack([head, np.array(tool.bump_m) @ pose[:3, :3].T + pose[:3, 3]])
    return np.vstack([shaft, head]), np.r_[np.full(len(shaft), tool.shaft_radius_m), np.zeros(len(head))]


def arm_clearance(model: ArmModel, q, floor_z_m: float, standing: Sequence[CleaningTool] = ()) -> float:
    """팔 자신·몸체·바닥·거치대에 서 있는 도구와의 최소 틈 (m)."""
    index, starts, ends, radii = arm_capsules(model, q)
    moving = index >= links.LINK_2                       # 받침과 link_1 은 몸체에 붙어 있다
    a, b, r = starts[moving], ends[moving], radii[moving]
    points = (a[:, None] + (b - a)[:, None] * np.linspace(0.0, 1.0, 9)[None, :, None])
    flat, radius = points.reshape(-1, 3), np.repeat(r, 9)
    gap = min(links.self_clearance_m(model, q), float((box_distance(flat) - radius).min()),
              float((flat[:, 2] - radius).min()) - floor_z_m)
    for tool in standing:
        p0, p1 = handle_segment(tool, handle_pose(tool, (*tool.ball_rest_m, 0.0, 0.0)))
        d = links.segment_distances(a, b, np.tile(p0, (len(a), 1)), np.tile(p1, (len(a), 1)))
        gap = min(gap, float((d - r).min()) - tool.shaft_radius_m)
    return gap


def tool_clearance(model: ArmModel, q, tool: CleaningTool, tip, other: CleaningTool,
                   boxes: np.ndarray = BODY_BOXES) -> float:
    """든 도구와 몸체·팔(손목 앞까지)·다른 도구 사이 최소 틈 (m). 거치 홈 안에서는 홈 벽까지 거리."""
    points, radius = held_tool_points(tool, tip)
    gap = float((box_distance(points, boxes) - radius).min())
    index, starts, ends, radii = arm_capsules(model, q)
    far = index <= links.LINK_4
    a, b = handle_segment(tool, handle_pose(tool, tip))
    n = int(far.sum())
    d = links.segment_distances(starts[far], ends[far], np.tile(a, (n, 1)), np.tile(b, (n, 1)))
    gap = min(gap, float((d - radii[far]).min()) - tool.shaft_radius_m)
    p0, p1 = handle_segment(other, handle_pose(other, (*other.ball_rest_m, 0.0, 0.0)))
    d = links.segment_distances(a[None], b[None], p0[None], p1[None])
    return min(gap, float(d[0]) - tool.shaft_radius_m - other.shaft_radius_m)


# ── 경로 ───────────────────────────────────────────────────
class ToolPlanner:
    """도구 하나의 경로. 팔 자세 후보마다 끝까지 풀어 보고 틈이 충분하고 관절이 덜 도는 것을 고른다."""

    def __init__(self, model: ArmModel, params: TwoToolParams, tool: CleaningTool, other: CleaningTool):
        """other: 거치대에 서 있는 다른 도구 (부딪히지 않게 본다)."""
        self.model, self.p, self.tool, self.other = model, params, tool, other

    def route(self, lanes: Sequence[tuple], yaw: float, press_near: bool = False) -> list:
        """구간별 [(이름, 경유 자세들, 닦는 중, 속도 m/s)]. 앞 구간 끝 = 다음 구간 처음."""
        p, tool = self.p, self.tool
        offset = (z_rotation(yaw)[:3, :3] @ np.array([*tool.head_from_ball_xy_m, 0.0]))[:2]
        floor_ball = p.floor_z_m + tool.ball_height_m
        strokes = [(x - offset[0], y - offset[1]) for x, y in lane_points(lanes, p.passes_per_lane)]
        rest = np.array(tool.ball_rest_m)
        lifted = rest + [0.0, 0.0, p.lift_m]
        body_edge = 0.438 if tool.side < 0 else 0.395
        out_y = tool.side * (body_edge + p.side_gap_m + tool.head_size_m[1] / 2 + abs(tool.head_from_ball_xy_m[1]))
        pulled = np.array([rest[0], out_y, lifted[2]])
        low = np.array([rest[0], out_y, floor_ball + p.hover_m])
        # 가까운 끝에서 누르면 들고 도는 도구가 몸체에 닿기 쉽다. 첫 줄 안에서 먼 곳을 누르고 가까운 끝으로 당긴다
        press_x, press_y = min(p.press_x_m, strokes[0 if press_near else 1][0]), strokes[0][1]
        arc = _arc_points(self.model.mount[:2, 3], low[:2], (press_x, press_y), low[2])
        turn = np.linspace(0.0, yaw, len(arc) + 1)[1:]
        down = (press_x, press_y, floor_ball)
        pressed = (press_x, press_y, floor_ball - p.press_depth_m)
        path = [(x, y, pressed[2], yaw, tilt) for x, y, tilt in tilted_path(strokes, p)]
        back = [(x, y, pressed[2], yaw, tilt) for x, y, tilt in tilted_path([strokes[-1], strokes[0]], p)]
        return [
            ('거치대에서 들기', [(*rest, 0, 0), (*lifted, 0, 0)], False, p.carry_speed_mps / 2),
            ('옆으로 빼기', [(*lifted, 0, 0), (*pulled, 0, 0)], False, p.dock_speed_mps),
            ('바닥 가까이 내리기', [(*pulled, 0, 0), (*low, 0, 0)], False, p.carry_speed_mps),
            ('몸체 밖으로 돌아 앞으로', [(*low, 0, 0)] + [(*xyz, a, 0) for xyz, a in zip(arc, turn)], False,
             p.carry_speed_mps),
            ('위에서 누르기', [(*arc[-1], yaw, 0), (*down, yaw, 0), (*pressed, yaw, 0)], False,
             p.carry_speed_mps / 3),
            ('누른 채 눕히기', [(*pressed, yaw, 0), path[0]], False, p.stroke_speed_mps),
            ('위아래 왕복', path, True, p.stroke_speed_mps),
            ('첫 줄로 돌아가기', back, False, p.stroke_speed_mps),
        ]

    def follow(self, tips: np.ndarray, q: np.ndarray, hand_deg: float) -> Optional[np.ndarray]:
        """경유 자세를 q 에서 이어서 푼다. 못 풀거나 관절이 튀면 None."""
        hand = tcp_in_handle(self.tool, hand_deg)
        qs = []
        for tip in tips:
            target = handle_pose(self.tool, tip) @ hand
            if not qs:                                   # 앞 구간 끝이면 다시 풀지 않고 그대로 잇는다 (이음점이 튀지 않게)
                error = self.model._error(target, q)
                if np.linalg.norm(error[:3]) <= IK_POS_TOL_M and np.linalg.norm(error[3:]) <= IK_ROT_TOL_RAD:
                    qs.append(np.asarray(q, float))
                    continue
            solved, pos_err, rot_err = self.model.ik(target, q, iterations=60)
            if pos_err > IK_POS_TOL_M or rot_err > IK_ROT_TOL_RAD or (
                    qs and np.abs(solved - q).max() > MAX_JOINT_JUMP_RAD):
                return None
            q = solved
            qs.append(q)
        return np.array(qs)

    def clearance(self, qs, tips, name: str) -> tuple:
        """(최소 틈, 어디인지). 구간을 따라 팔과 든 도구를 본다."""
        boxes = ABOVE_SHELF if name == '거치대에서 들기' else BODY_BOXES
        worst = min(min(arm_clearance(self.model, q, self.p.floor_z_m, (self.other,)),
                        tool_clearance(self.model, q, self.tool, tip, self.other, boxes)) for q, tip in zip(qs, tips))
        return worst, name

    def start_poses(self, tip, hand_deg: float, count: int = 40) -> list:
        """한 자세의 서로 다른 팔 자세(어깨·팔꿈치·손목)들."""
        target = handle_pose(self.tool, tip) @ tcp_in_handle(self.tool, hand_deg)
        base = np.array([math.atan2(target[1, 3], target[0, 3] - self.model.mount[0, 3]), -0.3, 1.8, 0.0, 1.2, 0.0])
        rng, found = np.random.default_rng(0), []
        for _ in range(count):
            q, pos_err, rot_err = self.model.ik(target, base + rng.normal(0.0, (0.4, 0.7, 0.6, 1.3, 0.8, 1.6)),
                                                iterations=120)
            if pos_err > IK_POS_TOL_M or rot_err > IK_ROT_TOL_RAD:
                continue
            q = (q + math.pi) % (2 * math.pi) - math.pi
            if (np.all(q > self.model.lower) and np.all(q < self.model.upper)
                    and all(np.abs(q - other).max() > 0.1 for other in found)
                    and arm_clearance(self.model, q, self.p.floor_z_m) >= self.p.min_clearance_m):
                found.append(q)
        return found

    def solve(self, lanes: Sequence[tuple]) -> tuple:
        """
        줄 순서와 누르는 곳을 바꿔 가며 처음 풀리는 경로를 돌려준다 (solve_order 의 반환값).

        누출이 크면 첫 줄이 어느 쪽이냐에 따라 팔이 닿기도 하고 안 닿기도 한다.
        """
        reason = None
        for order, press_near in ((lanes, False), (lanes[::-1], False), (lanes, True)):
            try:
                return self.solve_order(order, press_near)
            except RuntimeError as error:
                reason = reason or error
        raise reason

    def solve_order(self, lanes: Sequence[tuple], press_near: bool) -> tuple:
        """가장 좋은 자세로 푼 [(구간, 경유 자세, 경유점 번호, 관절값)] 과 (최소 틈, 어디)."""
        p = self.p
        best, reason = None, '눕힌 자세를 푸는 팔 자세가 없습니다'
        for yaw_deg in self.tool.stroke_yaws_deg:
            route = self.route(lanes, math.radians(yaw_deg), press_near)
            dense = [interpolate_tips(leg[1], p.step_m, math.radians(p.step_deg)) for leg in route]
            lean = [leg[0] for leg in route].index('누른 채 눕히기')
            for hand_deg in (camera_out_deg(yaw_deg),):
                # 가장 어려운 자세(눕힌 첫 점)에서 시작해 앞뒤로 이어 푼다
                for seed in self.start_poses(dense[lean][0][-1], hand_deg):
                    solved = self._solve_from(dense, lean, seed, hand_deg)
                    if solved is None:
                        reason = reason if best else '이어서 풀리지 않는 구간이 있습니다'
                        continue
                    closed = self._close_loop(dense[-1], solved[-1], solved[lean][-1], hand_deg)
                    if closed is None:
                        reason = '왕복을 마치고 돌아온 팔 자세가 시작할 때와 다릅니다'
                        continue
                    dense_closed, solved[-1] = [*dense[:-1], closed[0]], closed[1]
                    worst = min(self.clearance(qs, tips, leg[0])
                                for leg, (tips, _), qs in zip(route, dense_closed, solved))
                    if worst[0] < p.min_clearance_m:
                        reason = f'{worst[1]} 에서 틈 {worst[0] * 1000:.0f} mm'
                        continue
                    travel = sum(float(np.abs(np.diff(qs, axis=0)).sum()) for qs in solved)
                    travel += float(np.abs(solved[0][0] - np.array(HOME_Q)).sum())
                    if best is None or travel < best[0]:
                        best = (travel, hand_deg, list(zip(route, dense_closed, solved)), worst)
        if best is None:
            raise RuntimeError(f'[{self.tool.name}] 청소 경로를 만들지 못했습니다: {reason}. '
                               '누출 중심이 stand_distance_m 거리에 오도록 로봇을 세우세요')
        return best[1:]

    def _close_loop(self, leg: tuple, qs: np.ndarray, q_first: np.ndarray, hand_deg: float) -> Optional[tuple]:
        """
        왕복 뒤 첫 점으로 돌아온 관절값을 처음 값에 맞춘다 (반납은 갈 때 관절값을 거꾸로 밟으므로 이어져야 한다).

        joint_5 가 0 에 가까운 곳에서는 joint_4·6 이 조금 달라도 손 자세가 같다. 그 차이만큼 제자리에서 손목을 되돌린다.
        """
        tips, marks = leg
        if np.abs(q_first - qs[-1]).max() > MAX_CLOSE_RAD:
            return None
        turn = _line(qs[-1], q_first, 0.02)[1:]
        target = handle_pose(self.tool, tips[-1]) @ tcp_in_handle(self.tool, hand_deg)
        if max(np.linalg.norm(self.model._error(target, q)[:3]) for q in turn) > CLOSE_POS_TOL_M:
            return None
        return (np.vstack([tips, np.tile(tips[-1], (len(turn), 1))]), marks), np.vstack([qs, turn])

    def _solve_from(self, dense, lean: int, seed, hand_deg: float) -> Optional[list]:
        solved, q = [None] * len(dense), seed
        for i in range(lean, -1, -1):
            back = self.follow(dense[i][0][::-1], q, hand_deg)
            if back is None:
                return None
            solved[i], q = back[::-1], back[-1]
        q = solved[lean][-1]
        for i in range(lean + 1, len(dense)):
            solved[i] = self.follow(dense[i][0], q, hand_deg)
            if solved[i] is None:
                return None
            q = solved[i][-1]
        return solved


def _spline(knots: np.ndarray, values: np.ndarray, at: np.ndarray) -> np.ndarray:
    """경유점을 모두 지나고 속도·가속도가 이어지는 3차 곡선 (natural cubic spline)."""
    h = np.diff(knots)
    slope = np.diff(values, axis=0) / h[:, None]
    bend = np.zeros_like(values)
    if len(knots) > 2:
        system = np.diag(2 * (h[:-1] + h[1:])) + np.diag(h[1:-1], 1) + np.diag(h[1:-1], -1)
        bend[1:-1] = np.linalg.solve(system, 6 * np.diff(slope, axis=0))
    i = np.clip(np.searchsorted(knots, at, side='right') - 1, 0, len(h) - 1)
    left, right, width = (at - knots[i])[:, None], (knots[i + 1] - at)[:, None], h[i][:, None]
    return ((bend[i] * right ** 3 + bend[i + 1] * left ** 3) / (6 * width)
            + (values[i] / width - bend[i] * width / 6) * right
            + (values[i + 1] / width - bend[i + 1] * width / 6) * left)


def _smooth_span(qs: np.ndarray, tips: np.ndarray, tip_speed: float, joint_speed: float, p: TwoToolParams) -> tuple:
    """
    멈춤에서 멈춤까지 한 토막: 속도·가속도 한계 안에서 가장 빠르게, SAMPLE_SEC 간격 (관절값, 경유 자세).

    경유점마다 시간을 따로 매기면 그 사이에서 속도가 계단처럼 바뀌어 팔이 덜컥거린다. 그래서 경로를 곡선으로 잇고,
    곡선을 따라가는 속도를 앞뒤로 훑어 정한다 (굽은 곳에서는 미리 줄인다).
    """
    keep = np.r_[True, np.linalg.norm(np.diff(qs, axis=0), axis=1) > 1e-6]
    qs, tips = qs[keep], tips[keep]
    if len(qs) < 2:
        return np.repeat(qs, 2, axis=0), np.repeat(tips, 2, axis=0)
    knots = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(qs, axis=0), axis=1))]
    values = np.hstack([qs, tips])
    grid = np.linspace(0.0, knots[-1], max(math.ceil(knots[-1] / 0.004), 40) + 1)
    step = grid[1]
    first = np.gradient(_spline(knots, values, grid), step, axis=0)
    second = np.gradient(first, step, axis=0)

    def sizes(d: np.ndarray) -> tuple:
        return np.abs(d[:, :6]).max(axis=1) + 1e-9, np.linalg.norm(d[:, 6:9], axis=1) + 1e-9, np.abs(d[:, 10]) + 1e-9

    joint1, move1, lean1 = sizes(first)
    joint2, move2, _ = sizes(second)
    speed = np.minimum.reduce([joint_speed / joint1, tip_speed / move1, math.radians(p.tilt_rate_deg_s) / lean1])
    # 가속도 한계의 절반은 굽은 길에, 절반은 빨라지고 느려지는 데 쓴다
    square = np.minimum.reduce([speed ** 2, p.joint_accel_rad_s2 / 2 / joint2, p.max_accel_mps2 / 2 / move2])
    gain = np.minimum(p.joint_accel_rad_s2 / 2 / joint1, p.max_accel_mps2 / 2 / move1)
    square[0] = square[-1] = 0.0
    for i in range(1, len(grid)):
        square[i] = min(square[i], square[i - 1] + 2 * step * min(gain[i - 1], gain[i]))
    for i in range(len(grid) - 2, -1, -1):
        square[i] = min(square[i], square[i + 1] + 2 * step * min(gain[i + 1], gain[i]))
    pace = np.sqrt(square)
    dt = 2 * step / (pace[:-1] + pace[1:])
    clock = np.r_[0.0, np.cumsum(dt)]
    window = max(round(p.blend_sec / SAMPLE_SEC), 1)
    count = math.ceil(clock[-1] / SAMPLE_SEC) + window
    t = np.clip((np.arange(count + window) - window + 1) * SAMPLE_SEC, 0.0, clock[-1])
    i = np.clip(np.searchsorted(clock, t, side='right') - 1, 0, len(dt) - 1)
    ahead = t - clock[i]
    along = grid[i] + pace[i] * ahead + (pace[i + 1] - pace[i]) / dt[i] * ahead ** 2 / 2
    total = np.cumsum(np.vstack([np.zeros(11), _spline(knots, values, np.clip(along, 0.0, knots[-1]))]), axis=0)
    smooth = (total[window:] - total[:-window]) / window                # 가속도가 한 번에 바뀌지 않게
    smooth[0], smooth[-1] = values[0], values[-1]
    return smooth[:, :6], smooth[:, 6:]


def _smooth_segment(name, tool, qs, tips, stops, tip_speed, joint_speed, p, closed, cleaning=False) -> ToolSegment:
    """stops 에서만 멈추는 구간. tips 가 없으면 빈손 이동."""
    points = tips if tips is not None else np.zeros((len(qs), 5))
    parts = [_smooth_span(qs[a:b + 1], points[a:b + 1], tip_speed, joint_speed, p)
             for a, b in zip([0, *stops], [*stops, len(qs) - 1])]
    q = np.vstack([parts[0][0]] + [part[0][1:] for part in parts[1:]])
    tip = np.vstack([parts[0][1]] + [part[1][1:] for part in parts[1:]])
    return ToolSegment(name, q, np.r_[0.0, np.full(len(q) - 1, SAMPLE_SEC)], closed, closed, cleaning, (), tool.name,
                       tip if tips is not None else None)


def _timed(name, tool, tips, marks, qs, speed, p: TwoToolParams, cleaning=False, closed=True) -> ToolSegment:
    """도구(또는 손)가 tips 를 따라가는 구간. 방향이 크게 꺾이는 곳에서만 멈춘다."""
    corners = [tips[0, :3]] + [tips[m, :3] for m in marks]
    stops = _turn_stops(corners[:-1], corners[1:], marks, 30.0)
    return _smooth_segment(name, tool, qs, tips, stops, speed, p.joint_speed_rad_s, p, closed, cleaning)


def _reversed(seg: ToolSegment, name: str) -> ToolSegment:
    return replace(seg, name=name, q=seg.q[::-1].copy(), dt=np.concatenate([[0.0], seg.dt[1:][::-1]]),
                   tips=seg.tips[::-1].copy())


class TwoToolPlan(Plan):
    """구간마다 속도가 이미 매끄럽게 매겨져 있어, 시각에 맞는 값을 그대로 꺼낸다."""

    def sample(self, t: float) -> tuple:
        """시각 t 의 (관절값 rad, 구간)."""
        index, local = self._locate(t)
        return self._at(self.segments[index].q, index, local), self.segments[index]

    def sample_tip(self, t: float) -> Optional[np.ndarray]:
        """시각 t 의 계획 자세 (볼 xyz, yaw, tilt). 빈손 이동이면 None."""
        index, local = self._locate(t)
        tips = self.segments[index].tips
        return None if tips is None else self._at(tips, index, local)

    def _locate(self, t: float) -> tuple:
        t = min(max(t, 0.0), self.duration_sec)
        index = max(int(np.searchsorted(self.starts, t, side='right')) - 1, 0)
        return index, t - self.starts[index]

    def _at(self, values: np.ndarray, index: int, local: float) -> np.ndarray:
        clock = np.cumsum(self.segments[index].dt)
        i = min(max(int(np.searchsorted(clock, local)), 1), len(clock) - 1)
        k = min(max((local - clock[i - 1]) / max(clock[i] - clock[i - 1], 1e-9), 0.0), 1.0)
        return values[i - 1] + (values[i] - values[i - 1]) * k


def _line(q0, q1, step_rad: float = 0.05) -> np.ndarray:
    n = max(math.ceil(np.abs(q1 - q0).max() / step_rad), 1)
    return np.array([q0 + (q1 - q0) * k / n for k in range(n + 1)])


def free_path(model: ArmModel, q0, q1, p: TwoToolParams, standing: Sequence[CleaningTool]) -> tuple:
    """빈손 관절 이동. 곧장 가면 닿을 때는 중간 자세 하나를 거친다.

    접은 자세(home)는 팔꿈치가 대걸레 손잡이에 거의 붙어 있다. 그래서 출발점이 이미 좁으면, 틈이 줄지 않고 벌어지는
    동안만 통과시킨다 (MAX_LEAVE_RAD 안에 정상 틈이 돼야 한다).
    반환: (관절값 (N, 6), 거쳐 가는 번호들, 출발 구간을 뺀 최소 틈).
    """
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    start_gap = arm_clearance(model, q0, p.floor_z_m, standing)

    def gap(qs) -> float:
        worst, last = 1e9, start_gap
        for q in qs:
            now = arm_clearance(model, q, p.floor_z_m, standing)
            leaving = now >= last - 1e-4 and last < p.min_clearance_m and np.abs(q - q0).max() <= MAX_LEAVE_RAD
            last = now
            if now < p.min_clearance_m and leaving:
                continue
            worst = min(worst, now)
            if worst < p.min_clearance_m:
                break
        return worst

    direct = _line(q0, q1)
    worst = gap(direct)
    if worst >= p.min_clearance_m:
        return direct, (), worst
    fixed_vias = [np.r_[q1[0], q0[1:]], np.r_[q0[0], q1[1:]], np.asarray(HOME_Q, float)]
    rng = np.random.default_rng(0)
    random_vias = [q0 + (q1 - q0) * rng.uniform(0, 1, 6) + rng.normal(0, 0.4, 6) for _ in range(300)]
    random_vias.sort(key=lambda via: np.abs(via - q0).max() + np.abs(q1 - via).max())
    for via in fixed_vias + random_vias:
        if np.any(via < model.lower) or np.any(via > model.upper):
            continue
        a, b = _line(q0, via), _line(via, q1)
        found = min(gap(a), gap(b))
        if found >= p.min_clearance_m:
            return np.vstack([a, b[1:]]), (len(a) - 1,), found
    raise RuntimeError(f'손잡이로 가는 길을 찾지 못했습니다 (곧장 가면 틈 {worst * 1000:.0f} mm)')


def _joint_move(name, tool, qs: np.ndarray, stops: tuple, p: TwoToolParams) -> ToolSegment:
    return _smooth_segment(name, tool, qs, None, stops, 1.0, p.joint_speed_rad_s * 0.75, p, False)


def shift_hand(model: ArmModel, q, offset_m) -> np.ndarray:
    """손 방향은 그대로 두고 위치만 offset_m (base_link xyz, 수 cm 이내) 옮긴 관절값."""
    q = np.asarray(q, float)
    target = model.fk(q)
    target[:3, 3] += offset_m
    for _ in range(3):
        error = model._error(target, q)
        jacobian = np.column_stack([(error - model._error(target, q + step)) / 1e-5 for step in np.eye(6) * 1e-5])
        q = q + np.linalg.solve(jacobian.T @ jacobian + 1e-6 * np.eye(6), jacobian.T @ error)
    return q


def _hold(name, tool, q, seconds: float, closed: bool, attached: bool, tip) -> ToolSegment:
    return ToolSegment(name, np.array([q, q]), np.array([0.0, seconds]), closed, attached, tool=tool.name,
                       tips=np.array([tip, tip], float))


def plan_tool(model: ArmModel, p: TwoToolParams, tool: CleaningTool, other: CleaningTool,
              lanes: Sequence[tuple], start_q, return_home: bool = True,
              end_q=None) -> tuple:
    """도구 하나: 집기 → 누르기 → 눕히기 → 왕복 → 반납 (return_home=True 면 end_q/start_q 복귀). 반환: (구간들, 검사 결과)."""
    planner = ToolPlanner(model, p, tool, other)
    hand_deg, solved, worst = planner.solve(lanes)
    home = np.asarray(start_q, float)
    final_q = np.asarray(end_q if end_q is not None else start_q, float)
    rest = np.array([*tool.ball_rest_m, 0.0, 0.0])
    above_tips, marks = interpolate_tips([rest, rest + [0, 0, p.approach_m, 0, 0]], p.step_m, 1.0)
    above_q = planner.follow(above_tips, solved[0][2][0], hand_deg)
    if above_q is None:
        raise RuntimeError(f'[{tool.name}] 손잡이 위에서 내려오는 자세를 풀지 못했습니다')
    raise_hand = _timed('손 빼기', tool, above_tips, marks, above_q, p.carry_speed_mps / 2, p, closed=False)
    legs = [_timed(leg[0], tool, tips, marks, qs, leg[3], p, leg[2]) for leg, (tips, marks), qs in solved]
    take, strokes, back = legs[:6], legs[6], legs[7]
    # 빈손 이동은 두 도구 모두 서 있는 상태로 본다
    free_q, stops, free = free_path(model, home, above_q[-1], p, (tool, other))
    reach = _joint_move('손잡이 위로', tool, free_q, stops, p)
    segs = [
        reach, _reversed(raise_hand, '손잡이로 내려가기'),
        _hold('잡기', tool, above_q[0], p.grip_sec, True, False, rest), *take[:5],
        _hold('누르고 멈추기', tool, take[4].q[-1], p.press_sec, True, True, take[4].tips[-1]),
        take[5], strokes, back,
        *(_reversed(seg, name) for seg, name in zip(take[:1:-1], (
            '당기며 세우기', '바닥에서 들기', '옆으로 돌아가기', '거치대 높이로 올리기'))),
        _hold(ALIGN_STEP, tool, take[1].q[-1], p.dock_align_sec, True, True, take[1].tips[-1]),
        _reversed(take[1], '거치 홈에 넣기'), _reversed(take[0], '거치대에 내려놓기'),
        _hold('놓기', tool, above_q[0], p.grip_sec, False, False, rest), raise_hand,
    ]
    if return_home:
        if arm_clearance(model, final_q, p.floor_z_m, (tool, other)) < p.min_clearance_m:
            # HOME_Q 는 밀대 거치대와 -3.6 mm 로 가까워(min_clearance_m 미만) j1 을 세운 안전 접힘 자세로 복귀한다
            final_q = np.array([0.0, -1.0, 2.007, 0.0, 1.309, 0.0], float)
        ret_q, ret_stops, ret_free = free_path(model, above_q[-1], final_q, p, (tool, other))
        free = min(free, ret_free)
        segs.append(_joint_move('처음 자세로', tool, ret_q, ret_stops, p))
    # 손잡이 바로 위아래는 잡으러 가는 곳이라 그 도구는 뺀다
    grab = min(arm_clearance(model, q, p.floor_z_m, (other,)) for q in above_q)
    if grab < p.min_clearance_m:
        raise RuntimeError(f'[{tool.name}] 손잡이 위아래의 틈이 부족합니다 ({grab * 1000:.0f} mm)')
    return segs, {'tool': tool.name, 'min_clearance_m': min(worst[0], free, grab), 'where': worst[1],
                  'hand_deg': hand_deg, 'lanes': list(lanes), 'end_q': above_q[-1]}


def plan_two_tool_cleaning(model: ArmModel, p: TwoToolParams, lanes_by_tool: dict,
                           start_q=HOME_Q, tools: Sequence[CleaningTool] = TOOL_ORDER) -> tuple:
    """
    오른쪽 도구 → 왼쪽 도구 전체 경로 (중간에 홈 자세를 거치지 않고 바로 다음 도구로 이동). 반환: (Plan, 검사 결과들).

    tools 가 하나면 그 도구만 쓰고 처음 자세로 돌아온다 (다른 도구는 거치대에 서 있는 장애물).
    """
    if len(tools) not in (1, 2) or any(not lanes_by_tool.get(t.name) for t in tools):
        raise ValueError('도구 한두 개와 각 도구의 줄이 필요합니다')
    segs, reports = [], []
    cur_q = np.asarray(start_q, float)
    if len(tools) == 1:
        tool = tools[0]
        other = next(t for t in TOOL_ORDER if t.name != tool.name)
        part, report = plan_tool(model, p, tool, other, lanes_by_tool[tool.name], cur_q,
                                 return_home=True, end_q=start_q)
        return TwoToolPlan(part, np.eye(4), np.eye(4)), [report]
    for idx, (tool, other) in enumerate((tuple(tools), tuple(tools)[::-1])):
        is_last = idx == 1
        part, report = plan_tool(model, p, tool, other, lanes_by_tool[tool.name], cur_q,
                                 return_home=is_last, end_q=start_q)
        segs += part
        reports.append(report)
        cur_q = report['end_q']
    return TwoToolPlan(segs, np.eye(4), np.eye(4)), reports


def default_model(p: TwoToolParams, mount: Optional[np.ndarray] = None) -> ArmModel:
    """USD 에서 읽은 팔 받침 위치의 M0609."""
    return ArmModel(mount if mount is not None else make_pose((0.3, 0.0, 0.7158)), tcp_offset_m=p.tcp_offset_m)
