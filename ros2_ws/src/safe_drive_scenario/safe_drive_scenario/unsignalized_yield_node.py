"""Publish yield permission for a pedestrian at an unsignalized junction."""

from typing import Optional

from gazebo_msgs.msg import ModelStates
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from safe_drive_scenario.unsignalized_yield import (
    crossing_requires_yield, direction_from_name, YieldPolicy,
)
from safe_drive_scenario.node_runner import init_ros, spin_until_stopped


class UnsignalizedYield(Node):
    """Check actual Gazebo actor presence before publishing entry permission."""

    def __init__(self) -> None:
        super().__init__('unsignalized_yield')
        self.declare_parameter('pedestrian_present', True)
        self._pedestrian_present = bool(
            self.get_parameter('pedestrian_present').value)
        self.declare_parameter('model_timeout', 1.0)
        self.declare_parameter('crossing_clear_y', 4.5)
        self._model_timeout = float(self.get_parameter('model_timeout').value)
        self._crossing_clear_y = float(self.get_parameter('crossing_clear_y').value)
        if self._model_timeout <= 0.0:
            raise ValueError('model_timeout must be positive')
        if self._crossing_clear_y <= 4.25:
            raise ValueError('crossing_clear_y must be beyond the north road edge')
        self.declare_parameter('yield_release', 'full_crossing')
        self.declare_parameter('pedestrian_direction', 'northbound')
        self.declare_parameter('lane_clear_margin', 1.0)
        self._policy = YieldPolicy(
            release=str(self.get_parameter('yield_release').value),
            direction=direction_from_name(
                str(self.get_parameter('pedestrian_direction').value)),
            lane_clear_margin=float(self.get_parameter('lane_clear_margin').value))
        self.get_logger().info(
            f'Yield release {self._policy.release}; pedestrian direction '
            f'{"+y" if self._policy.direction > 0 else "-y"}; '
            f'lane margin {self._policy.lane_clear_margin:.2f} m')
        self._state: Optional[str] = None
        self._pedestrian_y: Optional[float] = None
        self._last_models_time = None
        self._last_observation: Optional[str] = None
        self._publisher = self.create_publisher(
            Bool, '/safe_drive/ego/yield_required', 10
        )
        self._observation_publisher = self.create_publisher(
            String, '/safe_drive/ego/crossing_observation', 10)
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(String, '/safe_drive/scenario/state',
                                 self._on_state, qos)
        self.create_subscription(ModelStates, '/safe_drive/gazebo/model_states',
                                 self._on_models, 10)
        self.create_timer(0.1, self._publish)

    def _on_state(self, message: String) -> None:
        if message.data != self._state:
            self._state = message.data
            self.get_logger().info(f'Pedestrian scenario state {self._state}')
        self._publish()

    def _on_models(self, message: ModelStates) -> None:
        try:
            index = message.name.index('safe_drive_pedestrian')
        except ValueError:
            self._pedestrian_y = None
        else:
            self._pedestrian_y = message.pose[index].position.y
        self._last_models_time = self.get_clock().now()

    def _publish(self) -> None:
        models_fresh = (self._last_models_time is not None and
                        (self.get_clock().now() - self._last_models_time
                         ).nanoseconds / 1e9 <= self._model_timeout)
        message = Bool()
        message.data = crossing_requires_yield(
            self._pedestrian_present, self._state, models_fresh,
            self._pedestrian_y, self._crossing_clear_y, self._policy)
        self._publisher.publish(message)
        if not models_fresh:
            observation = 'UNKNOWN'
        elif self._pedestrian_y is None:
            observation = ('EXPECTED_BUT_MISSING' if self._pedestrian_present
                           else 'NO_PEDESTRIAN')
        elif not message.data:
            observation = 'PEDESTRIAN_CLEAR'
        else:
            observation = 'PEDESTRIAN_PRESENT'
        self._observation_publisher.publish(String(data=observation))
        if observation != self._last_observation:
            self.get_logger().info(f'Crossing observation {observation}')
            self._last_observation = observation


def main(args: Optional[list[str]] = None) -> None:
    init_ros(args)
    node = UnsignalizedYield()
    try:
        spin_until_stopped(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
