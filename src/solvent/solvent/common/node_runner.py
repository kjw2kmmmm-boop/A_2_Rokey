"""
노드 main() 공통 실행기 (AGENTS.md 7번 형태).

기본 rclpy.init() + rclpy.spin() 은 Ctrl+C 때 ROS 가 먼저 꺼져서 finally 의 정지 명령이 'context is invalid' 로
실패한다(Jazzy 확인). 로봇·밸브를 움직이는 노드는 모두 이 실행기를 써서 종료 때 stop_safely() 가 실제로 나가게 한다.

    def main(args=None):
        run_node(ArmControllerNode, args)          # 노드에 stop_safely() 가 있으면 종료 때 부른다

⚠ 프로세스가 강제 종료(kill -9)되면 이 처리도 안 된다 → 받는 쪽 명령 watchdog(common.watchdog)이 함께 있어야 한다.
"""
from typing import Callable, Optional, Union

import rclpy
from rclpy.executors import Executor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

SPIN_PERIOD_SEC = 0.1   # Ctrl+C 를 확인하는 주기. 콜백 지연과는 관계없다 (spin_once 는 일이 있으면 바로 돈다)


def run_node(node_factory: Callable[[], Node], args=None,
             executor: Optional[Union[Executor, Callable[[], Executor]]] = None,
             stop_method: str = 'stop_safely') -> int:
    """
    노드를 만들고 Ctrl+C 까지 돌린 뒤 안전하게 끝낸다. 반환: 종료 코드 (0 정상, 1 시작 실패).

    node_factory: 노드 클래스 또는 노드를 만드는 함수. 생성 중 ValueError/RuntimeError(설정 오류)는
                  fatal 로그를 남기고 1 을 돌려준다 (잘못된 값으로 조용히 도는 것보다 안전).
    executor: MultiThreadedExecutor 등을 쓰려면 넘긴다 (None 이면 기본 spin_once).
              실행기는 rclpy.init 뒤에만 만들 수 있으므로 클래스나 생성 함수를 넘기면 init 뒤에 만든다
              (예: executor=MultiThreadedExecutor). 이미 만든 실행기 객체도 그대로 받는다
    stop_method: 종료 때 부를 노드 메서드 이름 (없으면 건너뜀). 예외가 나도 destroy/shutdown 은 계속한다.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    exit_code = 0
    try:
        if executor is not None and not isinstance(executor, Executor):
            executor = executor()
        node = node_factory()
        if executor is not None:
            executor.add_node(node)
        while rclpy.ok():
            if executor is not None:
                executor.spin_once(timeout_sec=SPIN_PERIOD_SEC)
            else:
                rclpy.spin_once(node, timeout_sec=SPIN_PERIOD_SEC)
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError) as error:
        logger = node.get_logger() if node is not None else rclpy.logging.get_logger('run_node')
        logger.fatal(f'노드를 시작하지 못했거나 오류로 멈춤: {error}')
        exit_code = 1
    finally:
        if node is not None:
            _call_stop(node, stop_method)
            if executor is not None:
                executor.remove_node(node)
            node.destroy_node()
        rclpy.try_shutdown()
    return exit_code


def _call_stop(node: Node, stop_method: str) -> None:
    stop = getattr(node, stop_method, None)
    if stop is None:
        return
    try:
        stop()
    except Exception as error:  # noqa: B902 - 정지 실패를 알리고 종료 정리는 계속한다
        node.get_logger().error(f'{stop_method}() 실패: {error}')
