"""Run one rclpy node until Ctrl-C or SIGTERM, then shut it down cleanly."""

from __future__ import annotations

from collections.abc import Callable
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


def run_node(make_node: Callable[[], Node], args: list[str] | None = None,
             on_stop: Callable[[Node], None] | None = None) -> None:
    """
    Spin a node until SIGINT/SIGTERM, then call on_stop(node) while ROS is still up.

    rclpy's own signal handler would shut ROS down on Ctrl-C before on_stop could publish
    anything, so the signals are handled here. Ctrl-C in a terminal also reaches every node
    twice (the terminal signals the whole launch, then ros2 launch forwards SIGINT): only the
    first signal counts, so the second one cannot cut the cleanup short.
    """
    stopping = False

    def on_signal(signum: int, frame: object) -> None:
        # Only note it. Raising here would hit rclpy at a random point, and in the middle of
        # taking a message that comes out as a RuntimeError with a traceback.
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    node = None
    try:
        node = make_node()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=0.1)  # returning to Python lets the handler run
    except ExternalShutdownException:
        pass
    finally:
        # Ignore further signals until the process has exited. A flag is not enough: while the
        # interpreter exits, CPython resets Python handlers to the default, which kills.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if node is not None:
            if on_stop is not None and rclpy.ok():
                on_stop(node)
                time.sleep(0.2)  # let the middleware send it before the node goes away
            node.destroy_node()
        rclpy.try_shutdown()
