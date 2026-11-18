"""
Drive the integrated course: straight road, grid turns, signal, crossing, curve.

The course reuses the signal-intersection launch (signal node, controller,
route, lane and red-stop monitors) and adds the unsignalized-crossing decision
so the controller's mandatory stop at the outer crossing has a fresh input.
No crossing pedestrian is spawned at the outer crossing; with
``pedestrian:=true`` the signal-coordinated pedestrian crosses at the centre.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    signal_scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('safe_drive_bringup'), 'launch',
            'signal_intersection.launch.py',
        ])),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'world_file': 'connected_road.world',
            'route_config': 'connected_full_course.yaml',
            'spawn_x': '-230.0',
            'spawn_y': '-101.75',
            'spawn_yaw': '0.0',
            'monitor_red_stop': 'true',
            # With a 36 s cycle the light turns red about 4 s before the ego
            # (about 148 s into the course) reaches the stop line, so the
            # course shows a red stop and a green departure.
            'red_seconds': LaunchConfiguration('red_seconds'),
            'pedestrian': LaunchConfiguration('pedestrian'),
            'signal_source': LaunchConfiguration('signal_source'),
            'result_file': LaunchConfiguration('result_file'),
            'lane_result_file': LaunchConfiguration('lane_result_file'),
            'red_result_file': LaunchConfiguration('red_result_file'),
        }.items(),
    )
    # The outer crossing has no pedestrian here; the decision nodes still
    # publish /safe_drive/ego/yield_required so the mandatory stop can end.
    model_state_yield = Node(
        package='safe_drive_scenario', executable='unsignalized_yield',
        name='unsignalized_yield', output='screen',
        condition=UnlessCondition(LaunchConfiguration('sensor_decision')),
        parameters=[{'use_sim_time': True, 'pedestrian_present': False}],
    )
    sensor_yield = Node(
        package='safe_drive_control', executable='sensor_perception',
        name='crossing_sensor_perception', output='screen',
        condition=IfCondition(LaunchConfiguration('sensor_decision')),
        parameters=[{'use_sim_time': True, 'mode': 'crossing', 'crossing_x': 27.0}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('pedestrian', default_value='false'),
        DeclareLaunchArgument('signal_source', default_value='state'),
        DeclareLaunchArgument('sensor_decision', default_value='false'),
        DeclareLaunchArgument('red_seconds', default_value='17.0'),
        DeclareLaunchArgument('result_file',
                              default_value='/tmp/safe_drive_full_course_route.json'),
        DeclareLaunchArgument('lane_result_file',
                              default_value='/tmp/safe_drive_full_course_lanes.json'),
        DeclareLaunchArgument('red_result_file',
                              default_value='/tmp/safe_drive_full_course_red.json'),
        signal_scene, model_state_yield, sensor_yield,
    ])
