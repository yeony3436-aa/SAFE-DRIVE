"""ROS adapter for scene-calibrated camera and LiDAR driving observations."""

import math
import random
from typing import Optional

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, String

from safe_drive_control.sensor_perception import (
    Pose2D, cluster_centroid_y, crossing_occupied, lane_clear_blocked,
    orange_at_lidar_point, scan_crossing_points, signal_from_image,
)
from safe_drive_control.node_runner import init_ros, spin_until_stopped

# Keep about half a second of centroid history to estimate walking direction.
TRACK_WINDOW_S = 0.6


def yaw_from_odom(message: Odometry) -> float:
    q = message.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class SensorPerception(Node):
    """Emit conservative crossing and signal decisions from actual sensors."""

    def __init__(self) -> None:
        super().__init__('sensor_perception')
        self.declare_parameter('mode', 'crossing')
        self.declare_parameter('crossing_x', 27.0)
        self.declare_parameter('sensor_timeout', 0.7)
        self.declare_parameter('red_lamp_xyz', [-2.43, -3.55, 3.0])
        self.declare_parameter('yellow_lamp_xyz', [-2.43, -4.10, 3.0])
        self.declare_parameter('green_lamp_xyz', [-2.43, -4.65, 3.0])
        self.declare_parameter('yield_release', 'full_crossing')
        self.declare_parameter('lane_clear_margin', 1.0)
        self.declare_parameter('lane_north_y', 0.0)
        # Sensor degradation for risk experiments: each LiDAR scan is dropped
        # with this probability, from a seeded generator so runs repeat.
        self.declare_parameter('scan_drop_probability', 0.0)
        self.declare_parameter('degradation_seed', 0)
        self._mode = str(self.get_parameter('mode').value)
        if self._mode not in ('crossing', 'signal'):
            raise ValueError('mode must be crossing or signal')
        self._release = str(self.get_parameter('yield_release').value)
        if self._release not in ('full_crossing', 'lane_clear'):
            raise ValueError('yield_release must be full_crossing or lane_clear')
        self._lane_margin = float(self.get_parameter('lane_clear_margin').value)
        self._lane_north_y = float(self.get_parameter('lane_north_y').value)
        if not 0.0 < self._lane_margin < 4.0:
            raise ValueError('lane_clear_margin must be between 0 and 4 m')
        self._track: list[tuple[float, float]] = []
        self._last_scan_stamp: Optional[float] = None
        self._timeout = float(self.get_parameter('sensor_timeout').value)
        if self._timeout <= 0:
            raise ValueError('sensor_timeout must be positive')
        self._crossing_x = float(self.get_parameter('crossing_x').value)
        self._lamps = {
            color: tuple(float(v) for v in self.get_parameter(
                f'{color.lower()}_lamp_xyz').value)
            for color in ('RED', 'YELLOW', 'GREEN')
        }
        self._pose: Optional[Pose2D] = None
        self._odom_time = None
        self._image: Optional[Image] = None
        self._image_time = None
        self._scan: Optional[LaserScan] = None
        self._scan_drop_probability = float(
            self.get_parameter('scan_drop_probability').value)
        if not 0.0 <= self._scan_drop_probability < 1.0:
            raise ValueError('scan_drop_probability must be in [0, 1)')
        self._drop_rng = random.Random(int(self.get_parameter('degradation_seed').value))
        self.scans_received = 0
        self.scans_dropped = 0
        self._scan_time = None
        self._clear_scans = 0
        self._occupied_latched = False
        self._last_status: Optional[str] = None
        self._signal_pub = self.create_publisher(
            String, '/safe_drive/vehicle_signal/observed_state', 10)
        self._yield_pub = self.create_publisher(
            Bool, '/safe_drive/ego/yield_required', 10)
        self._status_pub = self.create_publisher(
            String, '/safe_drive/ego/sensor_observation', 10)
        self.create_subscription(Odometry, '/safe_drive/ego/odom',
                                 self._on_odom, 10)
        self.create_subscription(Image, '/safe_drive/ego/camera/image_raw',
                                 self._on_image, 10)
        if self._mode == 'crossing':
            self.create_subscription(LaserScan, '/safe_drive/ego/lidar/scan',
                                     self._on_scan, 10)
        self.create_timer(0.1, self._publish)

    def _on_odom(self, message: Odometry) -> None:
        p = message.pose.pose.position
        self._pose = Pose2D(p.x, p.y, yaw_from_odom(message))
        self._odom_time = self.get_clock().now()

    def _on_image(self, message: Image) -> None:
        self._image = message
        self._image_time = self.get_clock().now()

    def _on_scan(self, message: LaserScan) -> None:
        self.scans_received += 1
        if self._drop_rng.random() < self._scan_drop_probability:
            self.scans_dropped += 1
            self.get_logger().info(
                f'Dropped {self.scans_dropped}/{self.scans_received} scans',
                throttle_duration_sec=5.0)
            return
        self._scan = message
        self._scan_time = self.get_clock().now()

    def _fresh(self, stamp) -> bool:
        return (stamp is not None and
                (self.get_clock().now() - stamp).nanoseconds / 1e9 <= self._timeout)

    def _publish(self) -> None:
        if not self._fresh(self._odom_time) or not self._fresh(self._image_time):
            self._emit_unknown()
            return
        assert self._pose is not None and self._image is not None
        image = self._image
        if self._mode == 'signal':
            state = signal_from_image(
                image.data, image.width, image.height, image.step,
                image.encoding, self._pose, self._lamps)
            self._signal_pub.publish(String(data=state))
            self._status(state)
            return
        if not self._fresh(self._scan_time):
            self._emit_unknown()
            return
        assert self._scan is not None
        scan = self._scan
        points = scan_crossing_points(
            scan.ranges, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max, self._pose, self._crossing_x)
        occupied = crossing_occupied(points)
        blocking = occupied
        if self._release == 'lane_clear':
            blocking = occupied and self._lane_blocked(scan, points)
        if blocking:
            self._occupied_latched = True
            self._clear_scans = 0
        else:
            self._clear_scans += 1
            if self._clear_scans >= 3:
                self._occupied_latched = False
        orange = (occupied and orange_at_lidar_point(
            image.data, image.width, image.height, image.step,
            image.encoding, self._pose, points))
        self._yield_pub.publish(Bool(data=self._occupied_latched))
        if occupied and not self._occupied_latched:
            status = 'PEDESTRIAN_LEAVING_LANE'
        elif orange:
            status = 'PEDESTRIAN_CONFIRMED'
        elif self._occupied_latched:
            status = 'CROSSING_OCCUPIED'
        else:
            status = 'CROSSING_CLEAR'
        self._status(status)

    def _lane_blocked(self, scan: LaserScan,
                      points: list[tuple[float, float]]) -> bool:
        """Track the crossing cluster and apply the lane-clear rule."""
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if not crossing_occupied(points):
            self._track.clear()
        elif stamp != self._last_scan_stamp:
            centroid = cluster_centroid_y(points)
            assert centroid is not None
            self._track.append((stamp, centroid))
            self._track = [sample for sample in self._track
                           if stamp - sample[0] <= TRACK_WINDOW_S]
        self._last_scan_stamp = stamp
        return lane_clear_blocked(points, self._track, self._lane_north_y,
                                  self._lane_margin)

    def _emit_unknown(self) -> None:
        if self._mode == 'signal':
            self._signal_pub.publish(String(data='UNKNOWN'))
        else:
            self._yield_pub.publish(Bool(data=True))
        self._status('UNKNOWN')

    def _status(self, status: str) -> None:
        self._status_pub.publish(String(data=status))
        if status != self._last_status:
            self.get_logger().info(f'Sensor observation {status}')
            self._last_status = status


def main(args: Optional[list[str]] = None) -> None:
    init_ros(args)
    node = SensorPerception()
    try:
        spin_until_stopped(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
