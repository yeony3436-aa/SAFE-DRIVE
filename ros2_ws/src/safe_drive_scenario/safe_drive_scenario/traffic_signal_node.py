"""Drive separate vehicle and pedestrian signal faces from one phase clock."""

from typing import Optional

from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from safe_drive_scenario.traffic_signal import (
    DistanceTriggeredYellow, SignalTiming, cross_street_state)
from safe_drive_scenario.node_runner import init_ros, spin_until_stopped


class TrafficSignalNode(Node):
    """Publish both indications and update their distinct Gazebo fixtures."""

    # The eastbound and westbound faces share the east-west vehicle phase.
    # The pedestrian face sits beside the south crossing entry.
    LAMPS = {
        'vehicle_red_lamp': 'RED',
        'vehicle_yellow_lamp': 'YELLOW',
        'vehicle_green_lamp': 'GREEN',
        'westbound_vehicle_red_lamp': 'RED',
        'westbound_vehicle_yellow_lamp': 'YELLOW',
        'westbound_vehicle_green_lamp': 'GREEN',
        'pedestrian_dont_walk_lamp': 'DONT_WALK',
        'pedestrian_walk_lamp': 'WALK',
    }
    # North-south faces exist only in connected_road.world. Their phase is
    # derived from the east-west phase (see cross_street_state).
    CROSS_LAMPS = {
        'northbound_vehicle_red_lamp': 'RED',
        'northbound_vehicle_yellow_lamp': 'YELLOW',
        'northbound_vehicle_green_lamp': 'GREEN',
        'southbound_vehicle_red_lamp': 'RED',
        'southbound_vehicle_yellow_lamp': 'YELLOW',
        'southbound_vehicle_green_lamp': 'GREEN',
    }

    def __init__(self) -> None:
        super().__init__('traffic_signal')
        self.declare_parameter('red_seconds', 12.0)
        self.declare_parameter('green_seconds', 16.0)
        self.declare_parameter('yellow_seconds', 3.0)
        self.declare_parameter('pedestrian_walk_seconds', 10.5)
        self.declare_parameter('fixed_state', '')
        # Dilemma-zone mode: a positive distance turns the light yellow when
        # the eastbound ego front is that far before the stop line.
        self.declare_parameter('yellow_trigger_distance', -1.0)
        self.declare_parameter('all_red_seconds', 1.0)
        self.declare_parameter('stop_line_x', -9.25)
        self.declare_parameter('vehicle_front_offset', 2.1)
        self.declare_parameter('lamp_positions', [
            -2.43, -3.55, 3.00, -2.43, -4.10, 3.00,
            -2.43, -4.65, 3.00, 7.58, 3.55, 3.00,
            7.58, 4.10, 3.00, 7.58, 4.65, 3.00,
            -3.30, -4.53, 2.27,
            -3.30, -4.53, 1.89,
        ])
        self.declare_parameter('cross_street_lamps', False)
        # Keep aligned with add_cross_street_signals() in
        # safe_drive_sim/scripts/generate_connected_road.py.
        self.declare_parameter('cross_street_lamp_positions', [
            5.55, -4.39, 3.0, 6.10, -4.39, 3.0, 6.65, -4.39, 3.0,
            -1.55, 5.54, 3.0, -2.10, 5.54, 3.0, -2.65, 5.54, 3.0,
        ])
        positions = list(self.get_parameter('lamp_positions').value)
        if len(positions) != 3 * len(self.LAMPS):
            raise ValueError(
                f'lamp_positions must contain {len(self.LAMPS)} XYZ triples'
            )
        # (name, face group, indication, x, y, z) for every switchable lamp.
        self._lamps = [
            (name, 'pedestrian' if indication in ('WALK', 'DONT_WALK') else 'vehicle',
             indication, *map(float, positions[3 * i:3 * i + 3]))
            for i, (name, indication) in enumerate(self.LAMPS.items())]
        self._cross_enabled = bool(self.get_parameter('cross_street_lamps').value)
        if self._cross_enabled:
            cross = list(self.get_parameter('cross_street_lamp_positions').value)
            if len(cross) != 3 * len(self.CROSS_LAMPS):
                raise ValueError(f'cross_street_lamp_positions must contain '
                                 f'{len(self.CROSS_LAMPS)} XYZ triples')
            self._lamps += [
                (name, 'cross', indication, *map(float, cross[3 * i:3 * i + 3]))
                for i, (name, indication) in enumerate(self.CROSS_LAMPS.items())]
        self._timing = SignalTiming(
            red_seconds=float(self.get_parameter('red_seconds').value),
            green_seconds=float(self.get_parameter('green_seconds').value),
            yellow_seconds=float(self.get_parameter('yellow_seconds').value),
            pedestrian_walk_seconds=float(
                self.get_parameter('pedestrian_walk_seconds').value
            ),
        )
        self._fixed_state = str(self.get_parameter('fixed_state').value).upper()
        if self._fixed_state not in ('', 'RED', 'YELLOW', 'GREEN'):
            raise ValueError('fixed_state must be RED, YELLOW, GREEN, or empty')

        trigger = float(self.get_parameter('yellow_trigger_distance').value)
        self._trigger: Optional[DistanceTriggeredYellow] = None
        if trigger > 0.0:
            if self._fixed_state:
                raise ValueError('yellow_trigger_distance cannot be combined with fixed_state')
            self._trigger = DistanceTriggeredYellow(
                trigger_distance=trigger,
                yellow_seconds=float(self.get_parameter('yellow_seconds').value),
                all_red_seconds=float(self.get_parameter('all_red_seconds').value))
        self._stop_line_x = float(self.get_parameter('stop_line_x').value)
        self._front_offset = float(self.get_parameter('vehicle_front_offset').value)
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._vehicle_publisher = self.create_publisher(
            String, '/safe_drive/vehicle_signal/state', qos
        )
        self._pedestrian_publisher = self.create_publisher(
            String, '/safe_drive/pedestrian_signal/state', qos
        )
        self._cross_publisher = self.create_publisher(
            String, '/safe_drive/vehicle_signal/north_south_state', qos
        ) if self._cross_enabled else None
        self._all_red_seconds = float(self.get_parameter('all_red_seconds').value)
        self._set_state_client = self.create_client(
            SetEntityState, '/safe_drive/gazebo/set_entity_state'
        )
        self._start_time = None
        self._ego_ready = False
        self._states: Optional[tuple[str, str, str]] = None
        # Lamp models start in the world at the safe startup state (vehicle
        # RED, pedestrian DONT_WALK, cross street RED). Track what each shows
        # and move only lamps that must change, one service call at a time:
        # concurrent entity updates while the ego is spawning have crashed
        # gzserver (Gazebo Classic).
        self._lamp_lit = {name: indication in ('RED', 'DONT_WALK')
                          for name, _group, indication, *_xyz in self._lamps}
        self._desired_lit = dict(self._lamp_lit)
        self._in_flight: Optional[tuple[str, bool]] = None
        self.create_subscription(
            Odometry, '/safe_drive/ego/odom', self._on_ego_odom, 10
        )
        self.create_timer(0.2, self._update)

    def _on_ego_odom(self, message: Odometry) -> None:
        if self._trigger is not None and self._ego_ready:
            pose = message.pose.pose.position
            distance = self._stop_line_x - (pose.x + self._front_offset)
            now = self.get_clock().now().nanoseconds / 1e9
            if self._trigger.observe(now, distance):
                speed = message.twist.twist.linear.x
                self.get_logger().info(
                    f'Yellow triggered: ego front {distance:.2f} m before the stop '
                    f'line at {speed:.2f} m/s')
                self._update()
        if not self._ego_ready:
            self._ego_ready = True
            self.get_logger().info('Ego odometry ready; starting signal cycle')

    def _update(self) -> None:
        now = self.get_clock().now()
        if self._ego_ready and self._start_time is None:
            self._start_time = now
        # Seconds since the east-west face turned red and the red length,
        # when known, drive the north-south face.
        since_red: Optional[float] = None
        red_length: Optional[float] = None
        if self._start_time is None:
            # Gazebo may advance while the spawn service is still loading the
            # vehicle. Keep all signal faces safe until ego is observable.
            elapsed = 0.0
            vehicle, pedestrian = 'RED', 'DONT_WALK'
        else:
            elapsed = (now - self._start_time).nanoseconds / 1e9
            if self._trigger is not None:
                seconds = now.nanoseconds / 1e9
                vehicle, pedestrian = self._trigger.states_at(seconds)
                if vehicle == 'RED':
                    since_red = (seconds - self._trigger.triggered_at
                                 - self._trigger.yellow_seconds)
            else:
                vehicle = self._fixed_state or self._timing.state_at(elapsed)
                pedestrian = (
                    ('WALK' if vehicle == 'RED' else 'DONT_WALK')
                    if self._fixed_state else self._timing.pedestrian_state_at(elapsed)
                )
                if vehicle == 'RED':
                    if self._fixed_state:
                        since_red = elapsed
                    else:
                        timing = self._timing
                        since_red = elapsed % (timing.red_seconds + timing.green_seconds
                                               + timing.yellow_seconds)
                        red_length = timing.red_seconds
        cross = cross_street_state(vehicle, since_red, red_length, self._timing.yellow_seconds,
                                   self._all_red_seconds) if self._cross_enabled else 'NONE'
        states = (vehicle, pedestrian, cross)
        if states != self._states:
            self._states = states
            self.get_logger().info(
                f'Vehicle {vehicle}; pedestrian {pedestrian} at t={elapsed:.1f} s'
                + (f'; north-south {cross}' if self._cross_enabled else '')
            )
        self._vehicle_publisher.publish(String(data=vehicle))
        self._pedestrian_publisher.publish(String(data=pedestrian))
        if self._cross_publisher is not None:
            self._cross_publisher.publish(String(data=cross))
        if self._start_time is None:
            return  # leave the world's startup lamps alone until ego exists
        current = {'vehicle': vehicle, 'pedestrian': pedestrian, 'cross': cross}
        self._desired_lit = {name: current[group] == indication
                             for name, group, indication, *_xyz in self._lamps}
        self._drive_lamps()

    def _drive_lamps(self) -> None:
        """Send the next needed lamp move; switch lamps off before on."""
        if self._in_flight is not None:
            return
        changes = [name for name, lit in self._desired_lit.items()
                   if self._lamp_lit[name] != lit]
        if not changes:
            return
        if not self._set_state_client.service_is_ready():
            self.get_logger().warning(
                'Waiting for Gazebo lamp service', throttle_duration_sec=5.0
            )
            return
        changes.sort(key=lambda name: self._desired_lit[name])  # False first
        name = changes[0]
        lit = self._desired_lit[name]
        _, _, _, x, y, z = next(lamp for lamp in self._lamps if lamp[0] == name)
        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = name
        request.state.reference_frame = 'world'
        request.state.pose.position.x = x
        request.state.pose.position.y = y
        request.state.pose.position.z = z if lit else -2.0
        request.state.pose.orientation.w = 1.0
        self._in_flight = (name, lit)
        self._set_state_client.call_async(request).add_done_callback(self._on_lamp_updated)

    def _on_lamp_updated(self, future) -> None:
        name, lit = self._in_flight
        self._in_flight = None
        try:
            response = future.result()
            if response.success:
                self._lamp_lit[name] = lit
            else:
                self.get_logger().error(
                    f'Gazebo rejected lamp {name}; retrying', throttle_duration_sec=2.0)
        except Exception as error:  # pragma: no cover - ROS service failure path
            self.get_logger().error(f'Lamp update failed: {error}', throttle_duration_sec=2.0)
        self._drive_lamps()


def main(args: Optional[list[str]] = None) -> None:
    init_ros(args)
    node = TrafficSignalNode()
    try:
        spin_until_stopped(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
