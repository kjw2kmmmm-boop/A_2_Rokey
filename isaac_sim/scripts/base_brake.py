"""
멈춘 차체의 주차 브레이크 (Isaac Sim 5.x). 팔이 밸브를 돌릴 때 차체가 밀리지 않게 한다.

Ridgeback 은 가상 관절 3개(x, y, 회전)를 속도로 구동하고 위치는 붙잡지 않아, 멈춰 있어도 팔 힘만큼 미끄러진다.
실제 로봇은 바퀴가 버틴다. 주행 명령이 HOLD_AFTER_SEC 동안 0 이면 감쇠를 키워 붙잡고, 0 이 아닌 명령이
오면 바로 원래 값으로 돌린다. 주행할 때의 움직임은 바뀌지 않는다.
"""
import os

ROBOT_PATH = '/ridgeback'
COMMAND_TOPIC = '/ridgeback/joint_command'
JOINTS = {'dummy_base_prismatic_x_joint': ('linear', 1.0e6),      # 버틸 때 감쇠 (N·s/m)
          'dummy_base_prismatic_y_joint': ('linear', 1.0e6),
          'dummy_base_revolute_z_joint': ('angular', 1.0e5)}      # (N·m·s/deg)
MOVING_SPEED = 1.0e-4                                             # 이보다 작은 명령은 0 (m/s, rad/s)
HOLD_AFTER_SEC = 0.5


class BrakeTimer:
    """주행 명령으로 브레이크를 걸지 정한다."""

    def __init__(self) -> None:
        """명령이 온 적 없으면 멈춘 것으로 본다."""
        self.idle_sec = HOLD_AFTER_SEC

    def command(self, speeds) -> None:
        """주행 명령 하나. 움직이라는 명령이면 시간을 다시 잰다."""
        if any(abs(v) > MOVING_SPEED for v in speeds):
            self.idle_sec = 0.0

    def step(self, dt_sec: float) -> bool:
        """시간을 보내고 브레이크를 걸어야 하면 True."""
        hold = self.idle_sec >= HOLD_AFTER_SEC
        self.idle_sec += dt_sec
        return hold


class BaseBrake:
    """차체 관절의 감쇠를 바꾼다. stop() 으로 원래 값으로 돌리고 끝낸다."""

    def __init__(self, stage):
        """관절 3개를 찾는다. 하나라도 없으면 RuntimeError."""
        from isaac_common import ros2_bridge, sim_loop
        from pxr import Usd, UsdPhysics
        self.timer, self.held = BrakeTimer(), False
        self.drives = []
        for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH)):
            if prim.GetName() in JOINTS:
                kind, damping = JOINTS[prim.GetName()]
                attr = UsdPhysics.DriveAPI(prim, kind).GetDampingAttr()
                self.drives.append((attr, attr.Get(), damping))
        if len(self.drives) != len(JOINTS):
            raise RuntimeError(f'차체 관절 {len(JOINTS)}개 중 {len(self.drives)}개만 찾았습니다')
        ros2_bridge.enable_extension()
        import rclpy
        from sensor_msgs.msg import JointState
        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self.node = rclpy.create_node(f'base_brake_{os.getpid()}')
        self.node.create_subscription(JointState, COMMAND_TOPIC, lambda m: self.timer.command(m.velocity), 10)
        self.loop = sim_loop.UpdateLoop(self._on_update, 'base_brake').start()

    def _on_update(self, dt_sec: float) -> None:
        self._rclpy.spin_once(self.node, timeout_sec=0.0)
        hold = self.timer.step(dt_sec)
        if hold != self.held:
            self._apply(hold)

    def _apply(self, hold: bool) -> None:
        for attr, normal, strong in self.drives:
            attr.Set(strong if hold else normal)
        self.held = hold

    def stop(self) -> None:
        """감쇠를 되돌리고 구독을 끊는다."""
        self.loop.stop()
        self._apply(False)
        self.node.destroy_node()


def start() -> BaseBrake:
    """지금 열린 씬의 로봇에 브레이크를 단다."""
    import omni.usd
    return BaseBrake(omni.usd.get_context().get_stage())
