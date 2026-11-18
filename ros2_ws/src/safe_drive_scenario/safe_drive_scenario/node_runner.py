"""Run a node until SIGINT or SIGTERM without interrupting message conversion.

With rclpy's default handling, SIGINT raises ``KeyboardInterrupt`` wherever
Python is executing. When that happens while a received message is being
converted to a Python object, Humble reports ``RuntimeError: Unable to convert
call argument to Python object`` and the node exits with code 1, even though it
was only being stopped. Here the signal only sets a flag, and the spin loop
checks it between callbacks. The flag-only handlers stay installed until the
process exits: Ctrl+C in a terminal reaches every node directly and ros2
launch then forwards a second SIGINT, which must not interrupt shutdown.

The same file is kept in safe_drive_control, safe_drive_safety and
safe_drive_scenario so that no package depends on another for start-up code.
"""

import signal
from types import FrameType
from typing import Optional

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM)
SPIN_TIMEOUT_S = 0.1


def init_ros(args: Optional[list[str]] = None) -> None:
    """Initialize rclpy without its own signal handlers."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)


def spin_until_stopped(node: Node) -> None:
    """Spin ``node`` until a stop signal arrives or the context shuts down."""
    stop_requested = False

    def request_stop(_signum: int, _frame: Optional[FrameType]) -> None:
        nonlocal stop_requested
        stop_requested = True

    for stop_signal in STOP_SIGNALS:
        signal.signal(stop_signal, request_stop)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stop_requested and rclpy.ok():
            executor.spin_once(timeout_sec=SPIN_TIMEOUT_S)
    finally:
        executor.remove_node(node)
        executor.shutdown()
