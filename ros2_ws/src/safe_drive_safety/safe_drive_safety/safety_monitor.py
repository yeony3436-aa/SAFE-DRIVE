"""ROS 2 adapter for Gazebo ground-truth safety measurements."""

import json
import math
from pathlib import Path
from typing import Optional

from gazebo_msgs.msg import ContactsState, ModelStates
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, String
import yaml

from safe_drive_safety.metrics import (
    ActorMotion,
    body_clearance,
    pedestrian_contact,
    SafetyMetrics,
    yaw_from_quaternion,
)
from safe_drive_safety.node_runner import init_ros, spin_until_stopped


class SafetyMonitor(Node):
    """Track one scenario using simulator model states and contact events."""

    def __init__(self) -> None:
        super().__init__('safety_monitor')
        self.declare_parameter('safety_config', '')
        self.declare_parameter('output_file', '')
        self.declare_parameter('vehicle_front_offset', 2.1)
        self.declare_parameter('vehicle_rear_offset', 2.1)
        self.declare_parameter('crossing_half_length', 1.8)
        output_file = str(self.get_parameter('output_file').value)
        self._output_file = Path(output_file) if output_file else None
        self._result_saved = False
        config_path = str(self.get_parameter('safety_config').value)
        if not config_path:
            raise ValueError('safety_config is required')
        with Path(config_path).open(encoding='utf-8') as config_file:
            safety = yaml.safe_load(config_file)['safety']
        self._braking_threshold = float(safety['emergency_braking_deceleration'])
        if self._braking_threshold <= 0.0:
            raise ValueError('emergency_braking_deceleration must be positive')

        self._metrics = SafetyMetrics()
        self._scenario_id: Optional[str] = None
        self._crossing_x: Optional[float] = None
        self._front_offset = float(self.get_parameter('vehicle_front_offset').value)
        self._rear_offset = float(self.get_parameter('vehicle_rear_offset').value)
        self._crossing_half_length = float(
            self.get_parameter('crossing_half_length').value)
        self._ego_x_at_crossing_start: Optional[float] = None
        self._rear_clearance_at_crossing_start: Optional[float] = None
        self._minimum_front_gap_during_crossing: Optional[float] = None
        self._last_active_ego_speed: Optional[float] = None
        self._state = 'WAITING_FOR_EGO'
        self._finalized = False
        self._previous_command: Optional[tuple[float, float]] = None
        # Raw context for the first ego-pedestrian contact: ego planar speed
        # from Gazebo model states. Distinguishes a moving impact from a
        # non-reactive pedestrian walking into a stopped ego.
        self._latest_ego_speed: Optional[float] = None
        self._ego_speed_at_first_contact: Optional[float] = None
        self._ttc_publisher = self.create_publisher(
            Float64, '/safe_drive/safety/ttc', 10
        )
        latched_qos = QoSProfile(depth=1)
        latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._result_publisher = self.create_publisher(
            String, '/safe_drive/safety/result', latched_qos
        )
        self.create_subscription(
            String, '/safe_drive/scenario/current', self._on_current, latched_qos
        )
        self.create_subscription(
            String, '/safe_drive/scenario/state', self._on_state, latched_qos
        )
        self.create_subscription(
            ModelStates, '/safe_drive/gazebo/model_states', self._on_models, 10
        )
        self.create_subscription(
            ContactsState, '/safe_drive/ego/contacts', self._on_contacts, 10
        )
        self.create_subscription(
            Twist, '/safe_drive/ego/cmd_vel', self._on_command, 10
        )

    def _on_current(self, message: String) -> None:
        scenario = json.loads(message.data)
        self._scenario_id = str(scenario['id'])
        crossing_x = scenario.get('crossing_x')
        if isinstance(crossing_x, (int, float)):
            self._crossing_x = float(crossing_x)
        self._publish_result()

    def _on_state(self, message: String) -> None:
        self._state = message.data
        if self._state == 'CONTACT':
            self._metrics.collision = True
        if self._state in ('COMPLETED', 'TIMED_OUT', 'CONTACT'):
            self._finalized = True
        self._publish_result()

    def _on_models(self, message: ModelStates) -> None:
        if 'safe_drive_ego' in message.name:
            velocity = message.twist[message.name.index('safe_drive_ego')].linear
            self._latest_ego_speed = math.hypot(velocity.x, velocity.y)
        if self._finalized or self._state not in ('ARMED', 'ACTIVE'):
            return
        try:
            ego_index = message.name.index('safe_drive_ego')
            pedestrian_index = message.name.index('safe_drive_pedestrian')
        except ValueError:
            return

        def motion(index: int) -> ActorMotion:
            pose = message.pose[index].position
            velocity = message.twist[index].linear
            return ActorMotion(pose.x, pose.y, velocity.x, velocity.y)

        _, ttc = self._metrics.observe(motion(ego_index), motion(pedestrian_index))
        ego_pose = message.pose[ego_index]
        orientation = ego_pose.orientation
        pedestrian = message.pose[pedestrian_index].position
        self._metrics.observe_clearance(body_clearance(
            ego_pose.position.x, ego_pose.position.y,
            yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w),
            pedestrian.x, pedestrian.y, self._front_offset, self._rear_offset))
        if self._state == 'ACTIVE':
            ego = message.pose[ego_index].position
            if self._ego_x_at_crossing_start is None:
                self._ego_x_at_crossing_start = ego.x
                if self._crossing_x is not None:
                    self._rear_clearance_at_crossing_start = (
                        ego.x - self._rear_offset
                        - self._crossing_x - self._crossing_half_length)
            self._last_active_ego_speed = message.twist[ego_index].linear.x
            if self._crossing_x is not None:
                gap = self._crossing_x - self._front_offset - ego.x
                if (self._minimum_front_gap_during_crossing is None
                        or gap < self._minimum_front_gap_during_crossing):
                    self._minimum_front_gap_during_crossing = gap
        ttc_message = Float64()
        ttc_message.data = ttc if ttc is not None else float('nan')
        self._ttc_publisher.publish(ttc_message)
        self._publish_result()

    def _on_contacts(self, message: ContactsState) -> None:
        if not self._finalized and pedestrian_contact(message.states):
            if not self._metrics.collision:
                self._ego_speed_at_first_contact = self._latest_ego_speed
                self.get_logger().warning(
                    'First pedestrian contact; ego speed '
                    + ('unknown' if self._latest_ego_speed is None
                       else f'{self._latest_ego_speed:.2f} m/s'))
            self._metrics.collision = True
            self._publish_result()

    def _on_command(self, message: Twist) -> None:
        now = self.get_clock().now().nanoseconds / 1e9
        speed = message.linear.x
        if self._previous_command is not None and not self._finalized:
            previous_time, previous_speed = self._previous_command
            elapsed = now - previous_time
            if elapsed > 0.0 and previous_speed > speed:
                deceleration = (previous_speed - speed) / elapsed
                if deceleration >= self._braking_threshold:
                    self._metrics.emergency_braking = True
                    self._publish_result()
        self._previous_command = (now, speed)

    def _publish_result(self) -> None:
        if self._scenario_id is None:
            return
        message = String()
        message.data = json.dumps({
            'scenario_id': self._scenario_id,
            'state': self._state,
            'min_distance': self._metrics.min_distance,
            'min_ttc': self._metrics.min_ttc,
            # Chassis footprint to pedestrian cylinder; min_distance stays the
            # centre distance used by the predefined risk criterion.
            'min_body_clearance_m': self._metrics.min_body_clearance,
            'collision': self._metrics.collision,
            'emergency_braking': self._metrics.emergency_braking,
            'ego_speed_at_first_contact_mps': self._ego_speed_at_first_contact,
            'scenario_completed': self._state == 'COMPLETED',
            'minimum_front_gap_during_crossing_m':
                self._minimum_front_gap_during_crossing,
            'ego_speed_at_crossing_end_mps': self._last_active_ego_speed,
            'ego_x_at_crossing_start_m': self._ego_x_at_crossing_start,
            'rear_clearance_at_crossing_start_m':
                self._rear_clearance_at_crossing_start,
        }, sort_keys=True)
        self._result_publisher.publish(message)
        if self._finalized and self._output_file is not None and not self._result_saved:
            result = json.loads(message.data)
            result['end_sim_time'] = self.get_clock().now().nanoseconds / 1e9
            self._output_file.parent.mkdir(parents=True, exist_ok=True)
            self._output_file.write_text(json.dumps(result, indent=2) + '\n')
            self.get_logger().info(f'Safety result saved: {self._output_file}')
            self._result_saved = True


def main(args: Optional[list[str]] = None) -> None:
    init_ros(args)
    node = SafetyMonitor()
    try:
        spin_until_stopped(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
