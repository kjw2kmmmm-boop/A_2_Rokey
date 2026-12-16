"""Run unmodified team Gate class with orderly context shutdown in the isolated trial."""
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from solvent.phase1_b.control_gate import Gate

def main():
    stop=False
    def handle(*_):
        nonlocal stop
        stop=True
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,handle)
    signal.signal(signal.SIGTERM,handle)
    n=Gate()
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(n,timeout_sec=.05)
    finally:
        if rclpy.ok():
            n.nav.publish(Twist())
        n.destroy_node()
        rclpy.try_shutdown()
if __name__=='__main__':main()
