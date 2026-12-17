"""
프론트엔드에서 고른 탱크 앞에 누출을 만들고, 팔이 닦은 자리를 지운다 (Isaac Sim 5.x).

누출 모양·퍼짐·닦기는 팀 에셋 isaac_sim/assets/contamination/spill_live.py 를 그대로 쓴다.

실행 (창고 + 마스터 로봇 씬을 연 상태에서)
    Window → Script Editor → 이 파일 열기 → Run → ▶ Play
    다시 실행하면 이전 것을 끄고 새로 시작한다.

토픽 (std_msgs/String JSON. Isaac 의 Python 은 solvent_interfaces 를 못 읽는다)
    구독 /sim/leak_command  {id, action: spawn | clear, x, y, diameter_m}   ← leak_scenario_node
    발행 /sim/leak_state    {reply_id, success, message, active, leaking, x, y, diameter_m}

동작
    1. spawn: 바닥 바로 위에서 방울이 떨어져 웅덩이가 커진다. 요청한 지름이 되면 누출을 멈추고 웅덩이를 굳힌다
       (그대로 두면 계속 퍼져서 '누출이 안 멈췄다'고 보이고, 닦은 자리로 다시 흘러든다)
    2. 팔의 link_6 이 아래를 보고 헤드가 바닥에 닿을 높이면 그 자리를 닦고, 청소 도구 모양을 보여 준다
       (도구는 보이기만 한다. 실제로 잡지 않는다)
       leak_clean_bridge.py 를 켜면 실제로 잡은 도구가 닦으므로 이 동작은 하지 않는다
    3. 남은 양이 없으면 active=false

주의: 씬 파일에 저장(Ctrl+S)하지 않는다. /World/LeakScenario 가 팀원 씬에 남는다.
"""
import json
import math
import os
import sys
import time


def _add_isaac_scripts_to_path() -> None:
    """isaac_common 이 있는 isaac_sim/scripts 를 sys.path 에 넣는다 (Script Editor 는 __file__ 이 없을 수 있다)."""
    candidates = []
    try:
        candidates.append(os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    candidates += [os.environ.get('ISAAC_SCRIPTS_DIR', ''), os.getcwd(),
                   '~/a2_merge/isaac_sim/scripts', '~/project3/A_2_Rokey/isaac_sim/scripts',
                   '~/A_2_Rokey/isaac_sim/scripts']
    for folder in (os.path.expanduser(c) for c in candidates if c):
        if os.path.isfile(os.path.join(folder, 'isaac_common', '__init__.py')):
            assets = os.path.normpath(os.path.join(folder, '..', 'assets', 'contamination'))
            for path in (folder, assets):
                if path not in sys.path:
                    sys.path.insert(0, path)
            return
    raise RuntimeError('isaac_common 폴더를 찾지 못했습니다. ISAAC_SCRIPTS_DIR 환경변수에 '
                       'isaac_sim/scripts 경로를 넣거나 sys.path 에 직접 추가하세요')


_add_isaac_scripts_to_path()

import numpy as np  # noqa: E402,I100

ROOT_PATH = '/World/LeakScenario'
SPILL_PATH = f'{ROOT_PATH}/Spill'
JET_PATH = f'{ROOT_PATH}/Jet'          # 열린 밸브에서 뿜는 줄기 (leak_jet.py)
TOOL_PATH = f'{ROOT_PATH}/Tool'
COMMAND_TOPIC = '/sim/leak_command'          # solvent/common/constants.py SIM_LEAK_* 와 같다
SEVERITY_TOPIC = '/sim/leak_severity'
STATE_TOPIC = '/sim/leak_state'
PUBLISH_PERIOD_SEC = 0.5                      # 실제 시간. 느린 시뮬레이션에서도 연결이 끊긴 것으로 보이지 않게

DROP_HEIGHT_M = 0.05                          # 방울이 떨어지는 높이 (바닥 위)
SEVERITY = 'Strong'
GROW_SPEED = 3.0                              # 웅덩이가 커지는 속도 배율 (지름 0.3 m 까지 약 6초)
SEVERITY_SPEEDS = {'Weak': 1.0, 'Medium': 2.0, 'Strong': 3.0}
VALVE_OPEN_RAD, VALVE_CLOSED_RAD = math.radians(60.0), math.radians(10.0)
INSTANT = 'Instant'                           # 이 속도를 고르면 번지지 않고 처음부터 다 퍼져 있다
INSTANT_DEPTH_M = 0.0005                      # 한 번에 만드는 누출의 두께
# 누출 모양: Ryu 의 South_2 규격 (ryu_packages horizn_spill_north1.py, 2026-12-17). 탱크 폭 방향(x) 0.40 m,
# 통로 방향(y) 지름 그대로인 타원. 0.40 은 로봇이 탱크 옆에서 밸브를 잠글 때 차체와 떨어지는 폭 0.46 m 보다 여유를 둔 값
LEAK_WIDTH_M = 0.40
# 웅덩이 메쉬를 바닥 표시선(바닥 위 0.0045 m) 위로 올린다. Ryu 의 SURFACE_Z_OFFSET 0.0055 m 와 같은 높이가 되게
# spill_live 가 이미 더하는 0.00015 m 를 뺀다
MESH_LIFT_M = 0.0055 - 0.00015
MIN_AREA_M2 = 0.001                           # 남은 넓이가 이보다 작으면 다 닦인 것

# 도구 치수: config/amr_control.yaml tcp_offset_m, config/clean_area.yaml 과 같다
TCP_OFFSET_M = 0.19
TOOL_LENGTH_M = 0.40
HEAD_SIZE_M = (0.07, 0.24, 0.035)            # link_6 프레임 x, y, z
CLEAN_HEIGHT_M = 0.04                         # 헤드 밑면이 바닥에서 이 안이면 닦는 중
CLEAN_RADIUS_M = 0.12                         # 헤드 폭의 절반
CLEAN_DEPTH_RATE_MPS = 0.05                   # 1초에 빨아들이는 깊이 (한 번 지나가면 없어지게)
SHOW_TOOL_HEIGHT_M = 0.30                     # 이보다 높으면 도구를 숨긴다 (손목 카메라를 가리지 않게)
MIN_DOWNWARD = 0.9                            # link_6 z 축이 아래를 보는 정도 (cos)


def head_position(link6_world: np.ndarray) -> tuple:
    """link_6 월드 4x4 → (헤드 밑면 가운데 위치 m, 아래를 보는 정도 0~1)."""
    forward = link6_world[:3, 2]
    return link6_world[:3, 3] + forward * (TCP_OFFSET_M + TOOL_LENGTH_M), -float(forward[2])


def leak_half_axes(diameter_m: float) -> tuple:
    """누출 타원의 (x 반지름, y 반지름) m. 지름이 LEAK_WIDTH_M 보다 작으면 원."""
    return min(diameter_m, LEAK_WIDTH_M) / 2.0, diameter_m / 2.0


def inside_ellipse(x, y, center_xy, half_axes) -> np.ndarray:
    """격자 좌표 x, y(m) 가 center_xy 를 가운데로 한 타원 안인지."""
    return ((x - center_xy[0]) / half_axes[0]) ** 2 + ((y - center_xy[1]) / half_axes[1]) ** 2 <= 1.0


def shape_as_ellipse(model, center_xy, diameter_m: float) -> None:
    """
    spill_live 웅덩이가 타원 밖으로 번지지 않게 한다.

    _grid(격자를 넓힐 때마다 다시 부른다) 뒤에 타원 밖을 젖지 않는 칸으로 바꾼다. 원래는 사방으로 똑같이 번져 원이 된다.
    mesh 높이는 MESH_LIFT_M 만큼 올린다. 청소·크기 재기는 모델의 h 를 그대로 쓰므로 바뀌지 않는다.
    """
    half_axes = leak_half_axes(diameter_m)
    grid, mesh = model._grid, model.mesh

    def ellipse_grid() -> None:
        grid()
        model.wettable &= inside_ellipse(model.x, model.y, center_xy, half_axes)

    def lifted_mesh():
        points, *rest = mesh()                    # spill_live 는 (점, 인덱스) 를 돌려준다
        points = np.array(points, dtype=np.float32)
        if len(points):
            points[:, 2] += MESH_LIFT_M
        return (points, *rest)

    model._grid, model.mesh = ellipse_grid, lifted_mesh
    if hasattr(model, 'x'):
        model._grid()


def wet_size(model, threshold_m: float, cell_m: float) -> tuple:
    """젖은 셀로 잰 (지름 m, 넓이 m^2)."""
    rows, columns = np.nonzero(model.h >= threshold_m)
    if not len(rows):
        return 0.0, 0.0
    span = max(np.ptp(rows), np.ptp(columns)) + 1
    return float(span * cell_m), float(len(rows) * cell_m ** 2)


class CleanerSpill:
    """실제 도구(spill_physical_clean)가 닦는 위치를 LeakScenario 로 넘긴다."""

    def __init__(self, scenario: 'LeakScenario'):
        """누출이 다 닦여 없어진 뒤에도 쓸 수 있게 바닥 정보는 미리 잡아 둔다."""
        self._scenario = scenario
        self.floor = scenario.controller.floor

    def begin_cleaning(self, x: float, y: float, radius: float, depth_rate: float) -> None:
        """헤드가 (x, y) 월드 m 에 있다. 범위와 빠는 속도는 이 파일의 값을 쓴다."""
        if self._scenario.controller is not None:
            self._scenario.controller.begin_cleaning(x, y, CLEAN_RADIUS_M, CLEAN_DEPTH_RATE_MPS)

    def begin_head_cleaning(self, x, y, length, width, yaw, depth_rate) -> None:
        """Pass the actual head footprint; retain the scenario's removal rate."""
        if self._scenario.controller is not None:
            self._scenario.controller.begin_head_cleaning(
                x, y, length, width, yaw, CLEAN_DEPTH_RATE_MPS)

    def end_cleaning(self) -> None:
        """헤드가 바닥에서 떨어졌다."""
        if self._scenario.controller is not None:
            self._scenario.controller.end_cleaning()


class LeakScenario:
    """누출 하나를 만들고 지운다."""

    def __init__(self, stage):
        """지금 열린 씬에 누출 에셋을 붙이고 ROS 토픽을 연다."""
        from isaac_common import sim_loop
        import spill_live
        self.stage, self.spill_live = stage, spill_live
        self.controller = None
        self.center = (0.0, 0.0)
        self.target_diameter = 0.0
        self.growing = False
        self.valve_id, self.valve_opened = None, False      # 지금 새는 밸브
        self.jet = None                                      # 그 밸브에서 뿜는 줄기 (leak_jet.LeakJet)
        self.instant = False
        self.severity = SEVERITY
        self.grow_speed = GROW_SPEED
        self.external_cleaner = False     # True: leak_clean_bridge 가 실제 도구로 닦는다
        self.reply = None
        self.published_sec = 0.0
        self.link6_path = self._find_link6()
        self.tool_op = self._make_tool()
        self.node, self.publisher = self._start_ros()
        self.loop = sim_loop.UpdateLoop(self._on_update, 'leak_scenario').start()
        print(f'[누출] 준비 완료. 로봇 손목 {self.link6_path}')

    def stop(self) -> None:
        """루프와 ROS 노드를 끄고 만든 prim 을 지운다."""
        from isaac_common import usd_utils
        self.loop.stop()
        self.node.destroy_node()
        usd_utils.remove_prim_if_exists(self.stage, ROOT_PATH)

    def spill_for_cleaner(self) -> CleanerSpill:
        """실제 도구에 넘길 누출. 누출이 있을 때만 부른다."""
        return CleanerSpill(self)

    # ── 씬 ───────────────────────────────────────────────
    def _find_link6(self) -> str:
        from isaac_common import usd_utils
        from pxr import UsdPhysics
        found = usd_utils.find_prims(
            self.stage, predicate=lambda p: p.GetName() == 'link_6'
            and p.HasAPI(UsdPhysics.RigidBodyAPI))
        if not found:
            raise RuntimeError('link_6 강체를 찾지 못했습니다. 마스터 로봇이 있는 씬인지 확인하세요')
        return found[0].GetPath().pathString

    def _make_tool(self):
        from isaac_common import usd_utils
        from pxr import UsdGeom
        usd_utils.remove_prim_if_exists(self.stage, ROOT_PATH)
        UsdGeom.Xform.Define(self.stage, ROOT_PATH)
        tool = UsdGeom.Xform.Define(self.stage, TOOL_PATH)
        usd_utils.define_shape(self.stage, f'{TOOL_PATH}/Head', 'cube', HEAD_SIZE_M,
                               (0.0, 0.0, -HEAD_SIZE_M[2] / 2.0), (0.15, 0.15, 0.17))
        usd_utils.define_shape(self.stage, f'{TOOL_PATH}/Wand', 'cylinder', (0.016, TOOL_LENGTH_M),
                               (0.0, 0.0, -TOOL_LENGTH_M / 2.0), (0.75, 0.75, 0.78))
        UsdGeom.Imageable(tool).MakeInvisible()
        return usd_utils.set_matrix_pose(tool.GetPrim(), np.eye(4))

    def _spawn(self, x: float, y: float, diameter_m: float) -> None:
        from pxr import Gf, UsdGeom
        self._clear()
        asset = os.path.join(os.path.dirname(self.spill_live.__file__), 'Viscous_Spill.usda')
        prim = UsdGeom.Xform.Define(self.stage, SPILL_PATH).GetPrim()
        prim.GetReferences().AddReference(asset)
        translate = UsdGeom.Xformable(prim).AddTranslateOp()
        self.controller = self.spill_live.SpillController(self.stage, SPILL_PATH)
        translate.Set(Gf.Vec3d(x, y, self.controller.floor.z + DROP_HEIGHT_M))
        self.controller.start(self.severity)
        shape_as_ellipse(self.controller.model, (x, y), diameter_m)
        self.center, self.target_diameter, self.growing = (x, y), diameter_m, True

    def _fill(self, x: float, y: float, diameter_m: float) -> None:
        """번지는 과정 없이 지름 diameter_m 의 누출을 바로 깐다."""
        model, cell = self.controller.model, self.spill_live.CELL
        half = int(diameter_m / 2.0 / cell) + 20                 # 둘레에 마른 칸을 남긴다
        model.grid_min = np.rint(np.array([x, y]) / cell).astype(int) - half
        model.h = np.zeros((2 * half + 1, 2 * half + 1))
        model._grid()                                            # _spawn 에서 타원으로 감쌌다
        model.h[model.wettable] = INSTANT_DEPTH_M
        model.landed = 1
        self.instant = False
        self._freeze()
        self.controller.draw()

    def _open_valve(self, x: float, y: float) -> None:
        """새는 탱크의 아래 밸브를 연다. 로봇이 이걸 잠그는 것부터 대응이 시작된다."""
        import builtins
        import valve_turn
        self.valve_opened = False
        self.valve_id = valve_turn.open_leaking_valve(getattr(builtins, '_leak_valve_sim', None), x, y)
        self._start_jet(x, y)

    def _valve(self):
        """지금 새는 밸브 (valve_sim_setup.ValveHandle). 없으면 None."""
        import builtins
        sim = getattr(builtins, '_leak_valve_sim', None)
        if self.valve_id is None or sim is None:
            return None, None
        return sim, next((v for v in sim.valves if v.valve_id == self.valve_id), None)

    def _start_jet(self, x: float, y: float) -> None:
        """새는 밸브 손잡이에서 바닥 누출 가운데로 뿜는 줄기를 붙인다. 밸브가 없으면 줄기 없이 간다."""
        import leak_jet
        self._remove_jet()
        sim, valve = self._valve()
        if valve is None:
            print('[누출] 새는 밸브가 없어 줄기를 만들지 않음')
            return
        try:
            self.jet = leak_jet.LeakJet(self.stage, JET_PATH, sim._body_world(valve.handle_path)[:3, 3], (x, y))
        except (ImportError, ValueError, RuntimeError) as error:
            print(f'[누출] 밸브 줄기를 만들지 못함 (바닥 누출만 진행): {error}')
            self.jet = None

    def _update_jet(self, dt_sec: float) -> None:
        sim, valve = self._valve()
        if valve is None:
            self._remove_jet()
            return
        self.jet.update(dt_sec, math.degrees(valve.angle_rad(sim._body_world)))

    def _remove_jet(self) -> None:
        if self.jet is not None:
            self.jet.remove()
            self.jet = None

    def _clear(self) -> None:
        from isaac_common import usd_utils
        self.controller, self.growing = None, False
        self._remove_jet()
        usd_utils.remove_prim_if_exists(self.stage, SPILL_PATH)

    # ── ROS ──────────────────────────────────────────────
    def _start_ros(self) -> tuple:
        from isaac_common import ros2_bridge
        ros2_bridge.enable_extension()
        import rclpy
        from std_msgs.msg import String
        self._rclpy, self._string = rclpy, String
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node(f'leak_scenario_sim_{os.getpid()}')
        node.create_subscription(String, COMMAND_TOPIC, self._on_command, 10)
        node.create_subscription(String, SEVERITY_TOPIC, self._on_severity, 10)
        return node, node.create_publisher(String, STATE_TOPIC, 10)

    def _on_severity(self, message) -> None:
        value = str(message.data).strip()
        self.instant = value == INSTANT
        if value in SEVERITY_SPEEDS:
            self.severity = value
            self.grow_speed = SEVERITY_SPEEDS[value]
            print(f'[누출] 속도 설정: {self.severity} (배율 {self.grow_speed})')

    def _on_command(self, message) -> None:
        request_id, success, text = None, True, ''
        try:
            data = json.loads(message.data)
            request_id = data['id']
            if data['action'] == 'spawn':
                values = [float(data[key]) for key in ('x', 'y', 'diameter_m')]
                if not all(map(math.isfinite, values)) or values[2] <= 0.0:
                    raise ValueError(f'위치·지름이 잘못됨: {values}')
                self._spawn(*values)
                self._open_valve(values[0], values[1])
                if self.instant:
                    self._fill(*values)
            elif data['action'] == 'clear':
                self._clear()
            else:
                raise ValueError(f'모르는 요청: {data["action"]}')
        except (KeyError, TypeError, ValueError, RuntimeError) as error:
            success, text = False, f'{type(error).__name__}: {error}'
            print(f'[누출] 요청 실패: {text}')
        if request_id is not None:
            self._publish(request_id, success, text)

    def _size(self) -> tuple:
        if self.controller is None:
            return 0.0, 0.0
        return wet_size(self.controller.model, self.spill_live.THRESHOLD, self.spill_live.CELL)

    def _publish(self, reply_id=None, success: bool = True, message: str = '') -> None:
        diameter, _area = self._size()
        state = {'reply_id': reply_id, 'success': success, 'message': message,
                 'active': self.controller is not None, 'leaking': self.growing,
                 'x': self.center[0], 'y': self.center[1], 'diameter_m': round(diameter, 3)}
        self.publisher.publish(self._string(data=json.dumps(state, ensure_ascii=False)))

    # ── 매 프레임 ────────────────────────────────────────
    def _on_update(self, dt_sec: float) -> None:
        self._rclpy.spin_once(self.node, timeout_sec=0.0)
        head, downward = self._update_tool()
        if self.jet is not None:
            self._update_jet(dt_sec)       # 웅덩이를 다 깔았어도 밸브가 열려 있으면 계속 뿜는다
        if self.controller is not None:
            if self.growing:
                self.controller.advance(dt_sec * self.grow_speed)
                self._check_grown()
                self._check_valve()
            else:
                self._clean(head, downward, dt_sec)
        if time.monotonic() - self.published_sec >= PUBLISH_PERIOD_SEC:
            self.published_sec = time.monotonic()
            self._publish()

    def _check_grown(self) -> None:
        if self._size()[0] >= self.target_diameter:
            self._freeze()

    def _check_valve(self) -> None:
        """열렸던 밸브가 잠기면 목표 크기가 안 됐어도 그만 샌다."""
        import builtins
        if self.valve_id is None:
            return
        sim = builtins._leak_valve_sim
        angle = next(v.angle_rad(sim._body_world) for v in sim.valves if v.valve_id == self.valve_id)
        self.valve_opened = self.valve_opened or angle > VALVE_OPEN_RAD
        if self.valve_opened and angle < VALVE_CLOSED_RAD:
            print(f'[누출] {self.valve_id} 잠김: 누출을 멈춤')
            self._freeze()

    def _freeze(self) -> None:
        self.controller.resolve()
        self.controller.model.born.clear()               # 떨어지던 방울은 버린다
        self.controller.model.mobility[:] = 0.0          # 더 퍼지지 않게 굳힌다
        self.growing = False
        self.severity = SEVERITY
        self.grow_speed = GROW_SPEED
        print(f'[누출] 지름 {self._size()[0]:.2f} m 에서 멈춤')

    def _clean(self, head: np.ndarray, downward: float, dt_sec: float) -> None:
        self.controller.model.mobility[:] = 0.0          # 격자가 넓어지면 값이 되살아나 다시 굳힌다
        if not self.external_cleaner:
            height = float(head[2]) - self.controller.floor.z
            if height > CLEAN_HEIGHT_M or downward < MIN_DOWNWARD:
                self.controller.end_cleaning()
                return
            self.controller.begin_cleaning(float(head[0]), float(head[1]), CLEAN_RADIUS_M,
                                           CLEAN_DEPTH_RATE_MPS)
        elif self.controller.model.cleaning is None:
            return
        self.controller.advance(dt_sec)
        area = self._size()[1]
        # Physical head cleaning must not erase a visible leftover away from the head.
        if (area == 0.0 if self.external_cleaner else area < MIN_AREA_M2):
            print('[누출] 다 닦음')
            self._clear()

    def _update_tool(self) -> tuple:
        """도구 모양을 손목에 맞추고 (헤드 위치, 아래를 보는 정도) 를 돌려준다."""
        from isaac_common import usd_utils
        from pxr import UsdGeom
        link6 = usd_utils.world_transform(self.stage, self.link6_path)
        link6[:3, :3] /= np.linalg.norm(link6[:3, :3], axis=0)
        head, downward = head_position(link6)
        pose = link6.copy()
        pose[:3, 3] = head
        self.tool_op.Set(usd_utils.numpy_to_gf_matrix(pose))
        tool = UsdGeom.Imageable(self.stage.GetPrimAtPath(TOOL_PATH))
        if (not self.external_cleaner and downward > MIN_DOWNWARD
                and head[2] < SHOW_TOOL_HEIGHT_M):
            tool.MakeVisible()
        else:
            tool.MakeInvisible()
        return head, downward


def start() -> 'LeakScenario':
    """이전 실행을 끄고 새로 시작한다. 같은 Isaac 안에서 다시 Run 해도 하나만 돈다."""
    import builtins
    from isaac_common import usd_utils
    previous = getattr(builtins, '_leak_scenario', None)
    if previous is not None:
        previous.stop()
    builtins._leak_scenario = LeakScenario(usd_utils.get_stage())
    return builtins._leak_scenario


# Script Editor 는 __name__ 을 '__main__' 으로 두지 않을 수 있어, Isaac 안이면 바로 실행한다
if __name__ == '__main__' or 'omni.kit.app' in sys.modules:
    start()
