"""Small, scene-calibrated image and planar-scan observations.

Only image bytes, laser ranges, odometry, and fixed map geometry enter these
functions. Gazebo model poses and signal state remain validation data.
"""

from dataclasses import dataclass
import math


CAMERA_FORWARD_M = 1.3
CAMERA_HEIGHT_M = 1.30
CAMERA_HORIZONTAL_FOV_RAD = 1.3962634


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


def project_world_point(pose: Pose2D, point: tuple[float, float, float],
                        width: int, height: int) -> tuple[float, float, float] | None:
    """Project a known map point into the fixed forward camera."""
    camera_x = pose.x + CAMERA_FORWARD_M * math.cos(pose.yaw)
    camera_y = pose.y + CAMERA_FORWARD_M * math.sin(pose.yaw)
    dx, dy = point[0] - camera_x, point[1] - camera_y
    forward = math.cos(pose.yaw) * dx + math.sin(pose.yaw) * dy
    lateral = -math.sin(pose.yaw) * dx + math.cos(pose.yaw) * dy
    if forward <= 0.2:
        return None
    focal = width / (2.0 * math.tan(CAMERA_HORIZONTAL_FOV_RAD / 2.0))
    u = (width - 1) / 2.0 - focal * lateral / forward
    v = (height - 1) / 2.0 - focal * (point[2] - CAMERA_HEIGHT_M) / forward
    return u, v, forward


def count_color(image: bytes, width: int, height: int, step: int,
                encoding: str, u: float, v: float, radius: int,
                color: str) -> int:
    """Count saturated pixels in a small RGB/BGR image window."""
    if encoding not in ('rgb8', 'bgr8') or step < width * 3:
        return 0
    if len(image) < step * height:
        return 0
    count = 0
    for row in range(max(0, round(v) - radius),
                     min(height, round(v) + radius + 1)):
        for col in range(max(0, round(u) - radius),
                         min(width, round(u) + radius + 1)):
            index = row * step + col * 3
            a, g, b = image[index:index + 3]
            r, b = (a, b) if encoding == 'rgb8' else (b, a)
            if color == 'RED' and r > 155 and r > 1.55 * g and r > 1.7 * b:
                count += 1
            elif color == 'GREEN' and g > 125 and g > 1.4 * r and g > 1.3 * b:
                count += 1
            elif color == 'YELLOW' and r > 150 and g > 100 and b < 105 \
                    and r > 1.15 * g:
                count += 1
            elif color == 'ORANGE' and r > 75 and 0.27 * r < g < 0.75 * r \
                    and b < 0.45 * r:
                count += 1
    return count


def signal_from_image(image: bytes, width: int, height: int, step: int,
                      encoding: str, pose: Pose2D,
                      lamps: dict[str, tuple[float, float, float]]) -> str:
    """Classify the lit simulated lamp; return UNKNOWN if no clear evidence."""
    scores: dict[str, int] = {}
    for color, point in lamps.items():
        projected = project_world_point(pose, point, width, height)
        if projected is None:
            continue
        u, v, depth = projected
        if not (0 <= u < width and 0 <= v < height):
            continue
        focal = width / (2.0 * math.tan(CAMERA_HORIZONTAL_FOV_RAD / 2.0))
        radius = max(2, min(12, math.ceil(focal * 0.15 / depth) + 1))
        scores[color] = count_color(image, width, height, step, encoding,
                                    u, v, radius, color)
    if not scores:
        return 'UNKNOWN'
    winner = max(scores, key=scores.get)
    if scores[winner] < 2 or any(
            score >= scores[winner] * 0.75 for color, score in scores.items()
            if color != winner):
        return 'UNKNOWN'
    return winner


def scan_crossing_points(ranges: list[float], angle_min: float,
                         angle_increment: float, range_min: float,
                         range_max: float, pose: Pose2D, crossing_x: float,
                         road_south_y: float = -3.85,
                         road_north_y: float = 4.5
                         ) -> list[tuple[float, float]]:
    """Map finite LiDAR returns inside the configured crossing corridor."""
    result = []
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or not range_min <= distance <= range_max:
            continue
        angle = pose.yaw + angle_min + index * angle_increment
        x = pose.x + distance * math.cos(angle)
        y = pose.y + distance * math.sin(angle)
        if crossing_x - 0.9 <= x <= crossing_x + 0.9 \
                and road_south_y <= y <= road_north_y:
            result.append((x, y))
    return result


def crossing_occupied(points: list[tuple[float, float]],
                      minimum_points: int = 2) -> bool:
    """Require a compact cluster, rather than one noisy laser return."""
    if len(points) < minimum_points:
        return False
    for x, y in points:
        neighbors = sum(math.hypot(x - other_x, y - other_y) <= 0.65
                        for other_x, other_y in points)
        if neighbors >= minimum_points:
            return True
    return False


def cluster_centroid_y(points: list[tuple[float, float]]) -> float | None:
    """Return the mean y of the crossing returns, or None when empty."""
    if not points:
        return None
    return sum(y for _, y in points) / len(points)


def track_speed_y(track: list[tuple[float, float]],
                  minimum_span_s: float = 0.3) -> float | None:
    """Estimate y speed from (time, centroid_y) samples spanning enough time."""
    if len(track) < 2:
        return None
    (t0, y0), (t1, y1) = track[0], track[-1]
    if t1 - t0 < minimum_span_s:
        return None
    return (y1 - y0) / (t1 - t0)


def lane_clear_blocked(points: list[tuple[float, float]],
                       track: list[tuple[float, float]],
                       lane_north_y: float, margin: float,
                       minimum_away_speed: float = 0.15) -> bool:
    """Decide the lane-clear policy from LiDAR returns alone.

    The eastbound ego lane lies south of ``lane_north_y`` inside the scanned
    crossing corridor. Any return within ``margin`` of that lane blocks entry.
    A pedestrian already north of it blocks entry until the tracked returns
    show it walking north, away from the lane, at ``minimum_away_speed``.
    Standing still, walking toward the lane, or too short a track all block.
    """
    if not points:
        return False
    if any(y <= lane_north_y + margin for _, y in points):
        return True
    speed = track_speed_y(track)
    return speed is None or speed < minimum_away_speed


def orange_at_lidar_point(image: bytes, width: int, height: int, step: int,
                          encoding: str, pose: Pose2D,
                          points: list[tuple[float, float]]) -> bool:
    """Corroborate a LiDAR cluster with the simulated jacket's image color."""
    for x, y in points:
        projected = project_world_point(pose, (x, y, 1.08), width, height)
        if projected is None:
            continue
        u, v, depth = projected
        if 0 <= u < width and 0 <= v < height:
            radius = max(5, min(15, round(80 / depth)))
            if count_color(image, width, height, step, encoding,
                           u, v, radius, 'ORANGE') >= 3:
                return True
    return False
