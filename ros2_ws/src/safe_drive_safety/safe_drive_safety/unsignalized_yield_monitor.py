"""ROS adapter for independent unsignalized crossing stop measurements."""

import json
from pathlib import Path
from typing import Optional

from gazebo_msgs.msg import ContactsState, ModelStates
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from safe_drive_safety.metrics import pedestrian_contact
from safe_drive_safety.unsignalized_yield import (
    YieldCheckSettings, YieldObservation,
)
from safe_drive_safety.node_runner import init_ros, spin_until_stopped


class UnsignalizedYieldMonitor(Node):
    """Save an outcome when the front bumper first crosses the yield line."""

    def __init__(self) -> None:
        super().__init__('unsignalized_yield_monitor')
        self.declare_parameter('pedestrian_present', True)
        self.declare_parameter('yield_line_x', 22.75)
        self.declare_parameter('front_offset', 2.1)
        self.declare_parameter('required_margin', 0.6)
        self.declare_parameter('approach_window', 3.0)
        self.declare_parameter('stop_speed', 0.15)
        self.declare_parameter('stop_seconds', 1.0)
        self.declare_parameter('crossing_clear_y', 4.5)
        self.declare_parameter('model_timeout', 1.0)
        self.declare_parameter('output_file', '/tmp/safe_drive_unsignalized_yield.json')
        self.declare_parameter('yield_release', 'full_crossing')
        self.declare_parameter('pedestrian_direction', 'northbound')
        self.declare_parameter('lane_clear_margin', 1.0)
        direction_name = str(self.get_parameter('pedestrian_direction').value)
        if direction_name not in ('northbound', 'southbound'):
            raise ValueError('pedestrian_direction must be northbound or southbound')
        self._observation = YieldObservation(YieldCheckSettings(
            release=str(self.get_parameter('yield_release').value),
            direction=1 if direction_name == 'northbound' else -1,
            lane_clear_margin=float(self.get_parameter('lane_clear_margin').value),
            pedestrian_present=bool(self.get_parameter('pedestrian_present').value),
            line_x=float(self.get_parameter('yield_line_x').value),
            front_offset=float(self.get_parameter('front_offset').value),
            required_margin=float(self.get_parameter('required_margin').value),
            approach_window=float(self.get_parameter('approach_window').value),
            stop_speed=float(self.get_parameter('stop_speed').value),
            stop_seconds=float(self.get_parameter('stop_seconds').value),
            crossing_clear_y=float(self.get_parameter('crossing_clear_y').value),
        ))
        self._model_timeout = float(self.get_parameter('model_timeout').value)
        if self._model_timeout <= 0:
            raise ValueError('model_timeout must be positive')
        self._last_models_time = None
        self._pedestrian_y: Optional[float] = None
        self._pedestrian_vy: Optional[float] = None
        self._speed_reference: Optional[tuple[float, float]] = None
        self._output_file = Path(str(self.get_parameter('output_file').value))
        self._result_saved = False
        self._late_contact_logged = False
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(String, '/safe_drive/scenario/state',
                                 self._on_state, qos)
        self.create_subscription(Odometry, '/safe_drive/ego/odom',
                                 self._on_odometry, 10)
        self.create_subscription(ContactsState, '/safe_drive/ego/contacts',
                                 self._on_contacts, 10)
        self.create_subscription(ModelStates, '/safe_drive/gazebo/model_states',
                                 self._on_models, 10)

    def _on_state(self, message: String) -> None:
        self._observation.set_state(message.data)
        if message.data == 'TIMED_OUT':
            self._save_result()

    def _on_contacts(self, message: ContactsState) -> None:
        if pedestrian_contact(message.states):
            self._observation.collision = True
            if self._result_saved and not self._late_contact_logged:
                # The yield result covers only the approach up to line entry or
                # timeout; later contact is recorded by the safety monitor.
                self._late_contact_logged = True
                self.get_logger().warning(
                    'Pedestrian contact after the yield result was saved; '
                    'see the safety monitor result')

    def _on_models(self, message: ModelStates) -> None:
        now = self.get_clock().now()
        try:
            index = message.name.index('safe_drive_pedestrian')
        except ValueError:
            self._pedestrian_y = None
            self._pedestrian_vy = None
            self._speed_reference = None
        else:
            self._pedestrian_y = message.pose[index].position.y
            self._update_pedestrian_speed(now.nanoseconds / 1e9)
        self._last_models_time = now

    def _update_pedestrian_speed(self, seconds: float) -> None:
        """Estimate actor y speed from Gazebo poses over at least 0.3 s."""
        assert self._pedestrian_y is not None
        if self._speed_reference is None or seconds < self._speed_reference[0]:
            self._speed_reference = (seconds, self._pedestrian_y)
            return
        elapsed = seconds - self._speed_reference[0]
        if elapsed >= 0.3:
            self._pedestrian_vy = (
                self._pedestrian_y - self._speed_reference[1]) / elapsed
            self._speed_reference = (seconds, self._pedestrian_y)

    def _on_odometry(self, message: Odometry) -> None:
        if self._result_saved:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        models_fresh = (self._last_models_time is not None and
                        (self.get_clock().now() - self._last_models_time
                         ).nanoseconds / 1e9 <= self._model_timeout)
        if self._observation.observe(message.pose.pose.position.x,
                                     message.twist.twist.linear.x, stamp,
                                     models_fresh, self._pedestrian_y,
                                     self._pedestrian_vy):
            self._save_result()

    def _save_result(self) -> None:
        if self._result_saved:
            return
        result = self._observation.result()
        result['collision_window'] = (
            'until this result was saved (yield-line entry or timeout); '
            'later contact is in the safety monitor result')
        self._output_file.parent.mkdir(parents=True, exist_ok=True)
        self._output_file.write_text(json.dumps(result, indent=2) + '\n')
        self._result_saved = True
        self.get_logger().info(
            f'Yield result saved: {self._output_file}; passed={result["passed"]}')


def main(args: Optional[list[str]] = None) -> None:
    init_ros(args)
    node = UnsignalizedYieldMonitor()
    try:
        spin_until_stopped(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
