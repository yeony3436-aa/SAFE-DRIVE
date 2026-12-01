import math

from safe_drive_control.sensor_perception import (
    Pose2D, crossing_occupied, orange_at_lidar_point, project_world_point,
    scan_crossing_points, signal_from_image,
)


def test_camera_signal_reads_only_lit_lamp_pixels():
    pose = Pose2D(-18.0, -1.75, 0.0)
    lamps = {'RED': (-8.43, -3.55, 3.0),
             'YELLOW': (-8.43, -4.10, 3.0),
             'GREEN': (-8.43, -4.65, 3.0)}
    width, height = 320, 240
    pixels = bytearray(width * height * 3)
    for state, color in [('RED', (240, 15, 10))]:
        u, v, _ = project_world_point(pose, lamps[state], width, height)
        for y in range(round(v) - 1, round(v) + 2):
            for x in range(round(u) - 1, round(u) + 2):
                pixels[(y * width + x) * 3:(y * width + x) * 3 + 3] = bytes(color)
    assert signal_from_image(pixels, width, height, width * 3,
                             'rgb8', pose, lamps) == 'RED'
    green_pixels = bytearray(width * height * 3)
    u, v, _ = project_world_point(pose, lamps['GREEN'], width, height)
    for y in range(round(v) - 1, round(v) + 2):
        for x in range(round(u) - 1, round(u) + 2):
            green_pixels[(y * width + x) * 3:(y * width + x) * 3 + 3] = \
                bytes((10, 240, 15))
    assert signal_from_image(green_pixels, width, height, width * 3,
                             'rgb8', pose, lamps) == 'GREEN'
    assert signal_from_image(bytes(width * height * 3), width, height,
                             width * 3, 'rgb8', pose, lamps) == 'UNKNOWN'


def test_scan_cluster_occupies_crossing_and_camera_confirms_orange():
    pose = Pose2D(19.5, -1.75, 0.0)
    ranges = [math.inf] * 360
    for index in (176, 177, 178):
        ranges[index] = 7.5
    points = scan_crossing_points(ranges, -math.pi, 2 * math.pi / 359,
                                  0.2, 30.0, pose, 27.0)
    assert crossing_occupied(points)
    width, height = 320, 240
    pixels = bytearray(width * height * 3)
    u, v, _ = project_world_point(pose, (points[0][0], points[0][1], 1.08),
                                  width, height)
    for y in range(round(v) - 1, round(v) + 2):
        for x in range(round(u) - 1, round(u) + 2):
            pixels[(y * width + x) * 3:(y * width + x) * 3 + 3] = bytes((99, 42, 14))
    assert orange_at_lidar_point(pixels, width, height, width * 3,
                                 'rgb8', pose, points)
    assert not crossing_occupied([(27.0, 0.0)])


def test_lane_clear_blocks_inside_lane_band_and_until_moving_away():
    from safe_drive_control.sensor_perception import (
        cluster_centroid_y, lane_clear_blocked, track_speed_y,
    )
    in_lane = [(27.0, -1.0), (27.1, -0.9)]
    assert lane_clear_blocked(in_lane, [], 0.0, 1.0)
    # Within the margin north of the centerline still blocks.
    assert lane_clear_blocked([(27.0, 0.8), (27.1, 0.9)], [(0.0, 0.0), (0.5, 0.8)],
                              0.0, 1.0)
    far = [(27.0, 1.6), (27.1, 1.7)]
    assert math.isclose(cluster_centroid_y(far), 1.65)
    # Too short a track, standing still, or approaching all block.
    assert lane_clear_blocked(far, [(1.0, 1.6)], 0.0, 1.0)
    assert lane_clear_blocked(far, [(0.0, 1.65), (0.5, 1.65)], 0.0, 1.0)
    assert lane_clear_blocked(far, [(0.0, 2.2), (0.5, 1.65)], 0.0, 1.0)
    # Walking north away from the ego lane releases.
    assert math.isclose(track_speed_y([(0.0, 1.15), (0.5, 1.65)]), 1.0)
    assert not lane_clear_blocked(far, [(0.0, 1.15), (0.5, 1.65)], 0.0, 1.0)
    assert not lane_clear_blocked([], [], 0.0, 1.0)
