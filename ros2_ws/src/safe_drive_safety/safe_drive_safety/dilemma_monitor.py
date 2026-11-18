"""Save the measured outcome of a distance-triggered yellow approach."""

import json
from pathlib import Path
from typing import Optional

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from safe_drive_safety.dilemma import DilemmaObservation
from safe_drive_safety.node_runner import init_ros, spin_until_stopped


class DilemmaMonitor(Node):
    def __init__(self) -> None:
        super().__init__('dilemma_monitor')
        self.declare_parameter('output_file', '/tmp/safe_drive_dilemma.json')
        self.declare_parameter('stop_line_x', -9.25)
        self.declare_parameter('front_offset', 2.1)
        self.declare_parameter('settle_seconds', 3.0)
        self._output_file = Path(str(self.get_parameter('output_file').value))
        self._observation = DilemmaObservation(
            stop_line_x=float(self.get_parameter('stop_line_x').value),
            front_offset=float(self.get_parameter('front_offset').value),
            settle_seconds=float(self.get_parameter('settle_seconds').value))
        self._signal: Optional[str] = None
        self._saved = False
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(String, '/safe_drive/vehicle_signal/state', self._on_signal, qos)
        self.create_subscription(Odometry, '/safe_drive/ego/odom', self._on_odom, 10)

    def _on_signal(self, message: String) -> None:
        self._signal = message.data

    def _on_odom(self, message: Odometry) -> None:
        if self._saved:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        self._observation.observe(stamp, message.pose.pose.position.x,
                                  message.twist.twist.linear.x, self._signal)
        if self._observation.finished():
            self.save()

    def save(self) -> None:
        if self._saved:
            return
        result = self._observation.result()
        self._output_file.parent.mkdir(parents=True, exist_ok=True)
        self._output_file.write_text(json.dumps(result, indent=2) + '\n')
        self._saved = True
        self.get_logger().info(
            f'Dilemma result saved: {self._output_file}; outcome={result["outcome"]}')


def main(args: Optional[list[str]] = None) -> None:
    init_ros(args)
    node = DilemmaMonitor()
    try:
        spin_until_stopped(node)
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
