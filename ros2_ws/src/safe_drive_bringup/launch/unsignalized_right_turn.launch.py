"""Launch an outer-grid right turn that yields to a crossing pedestrian."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution, PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    route_file = PathJoinSubstitution([
        FindPackageShare('safe_drive_control'), 'config',
        'connected_unsignalized_right_turn.yaml',
    ])
    # The default pedestrian file follows the walking direction, so
    # pedestrian_direction:=southbound alone selects the approaching case.
    scenario_file = PathJoinSubstitution([
        FindPackageShare('safe_drive_scenario'), 'config',
        PythonExpression([
            "'unsignalized_crossing_southbound.yaml' if '",
            LaunchConfiguration('pedestrian_direction'),
            "' == 'southbound' else 'unsignalized_crossing.yaml'",
        ]),
    ])
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('safe_drive_sim'), 'launch', 'simulation.launch.py',
        ])),
        launch_arguments={
            'world': PathJoinSubstitution([
                FindPackageShare('safe_drive_sim'), 'worlds', 'connected_road.world',
            ]),
            'gui': LaunchConfiguration('gui'),
            'spawn_x': '10.0',
        }.items(),
    )
    crossing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('safe_drive_scenario'), 'launch',
            'sudden_pedestrian.launch.py',
        ])),
        launch_arguments={
            'scenario_config': LaunchConfiguration('scenario_config'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('pedestrian_present')),
    )
    safety = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('safe_drive_safety'), 'launch',
            'safety_monitor.launch.py',
        ])),
        launch_arguments={
            'output_file': LaunchConfiguration('safety_result_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('pedestrian_present')),
    )
    # One set of release-policy values feeds the model-state decision, the
    # sensor decision, and the independent monitor.
    policy = {
        'yield_release': LaunchConfiguration('yield_release'),
        'lane_clear_margin': ParameterValue(
            LaunchConfiguration('lane_clear_margin'), value_type=float),
    }
    direction = {'pedestrian_direction': LaunchConfiguration('pedestrian_direction')}
    controller = Node(
        package='safe_drive_control', executable='waypoint_follower',
        name='waypoint_follower', output='screen',
        parameters=[LaunchConfiguration('route_file'),
                    {'stop_on_pedestrian_contact': ParameterValue(
                        LaunchConfiguration('stop_on_contact'), value_type=bool)}],
    )
    yield_decision = Node(
        package='safe_drive_scenario', executable='unsignalized_yield',
        name='unsignalized_yield', output='screen',
        condition=UnlessCondition(LaunchConfiguration('sensor_decision')),
        parameters=[{
            'use_sim_time': True,
            'pedestrian_present': ParameterValue(
                LaunchConfiguration('pedestrian_present'), value_type=bool),
            'crossing_clear_y': ParameterValue(
                LaunchConfiguration('crossing_clear_y'), value_type=float),
        }, policy, direction],
    )
    # The sensor decision infers walking direction from LiDAR tracking; it is
    # not given the configured pedestrian direction.
    sensor_decision = Node(
        package='safe_drive_control', executable='sensor_perception',
        name='crossing_sensor_perception', output='screen',
        condition=IfCondition(LaunchConfiguration('sensor_decision')),
        parameters=[{'use_sim_time': True, 'mode': 'crossing',
                     'crossing_x': 27.0,
                     'scan_drop_probability': ParameterValue(
                         LaunchConfiguration('scan_drop_probability'), value_type=float),
                     'degradation_seed': ParameterValue(
                         LaunchConfiguration('degradation_seed'), value_type=int)},
                    policy],
    )
    yield_monitor = Node(
        package='safe_drive_safety', executable='unsignalized_yield_monitor',
        name='unsignalized_yield_monitor', output='screen',
        parameters=[{'use_sim_time': True,
                     'pedestrian_present': ParameterValue(
                         LaunchConfiguration('pedestrian_present'), value_type=bool),
                     'crossing_clear_y': ParameterValue(
                         LaunchConfiguration('crossing_clear_y'), value_type=float),
                     'output_file': LaunchConfiguration('yield_result_file')},
                    policy, direction],
    )
    route_monitor = Node(
        package='safe_drive_safety', executable='route_monitor',
        name='route_monitor', output='screen',
        parameters=[{'use_sim_time': True,
                     'route_file': LaunchConfiguration('route_file'),
                     'output_file': LaunchConfiguration('route_result_file')}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'stop_on_contact', default_value='false',
            description='Demo option: ego stops and holds after pedestrian contact'),
        DeclareLaunchArgument('sensor_decision', default_value='false',
                              description='Use camera and LiDAR for crossing yield.'),
        DeclareLaunchArgument('pedestrian_present', default_value='true',
                              description='Spawn a crossing pedestrian when true.'),
        DeclareLaunchArgument('crossing_clear_y', default_value='4.5',
                              description='North-side y threshold in metres for a cleared actor.'),
        DeclareLaunchArgument(
            'yield_release', default_value='full_crossing',
            description='full_crossing waits for the whole road; lane_clear '
                        'releases once the pedestrian leaves the ego lane.'),
        DeclareLaunchArgument(
            'pedestrian_direction', default_value='northbound',
            description='Walking direction in the scenario YAML: northbound '
                        '(away from the ego lane) or southbound (toward it).'),
        DeclareLaunchArgument(
            'scan_drop_probability', default_value='0.0',
            description='Probability of dropping each LiDAR scan in sensor mode.'),
        DeclareLaunchArgument(
            'degradation_seed', default_value='0',
            description='Seed for scan dropout; pass seed:=N for Gazebo sensor noise.'),
        DeclareLaunchArgument(
            'lane_clear_margin', default_value='1.0',
            description='lane_clear release distance beyond the ego lane edge, m.'),
        DeclareLaunchArgument('route_file', default_value=route_file,
                              description='Absolute path to the controller route YAML.'),
        DeclareLaunchArgument('scenario_config', default_value=scenario_file,
                              description='Crossing pedestrian YAML when present; '
                                          'defaults to the file for pedestrian_direction.'),
        DeclareLaunchArgument('route_result_file',
                              default_value='/tmp/safe_drive_unsignalized_route.json'),
        DeclareLaunchArgument('yield_result_file',
                              default_value='/tmp/safe_drive_unsignalized_yield.json'),
        DeclareLaunchArgument('safety_result_file',
                              default_value='/tmp/safe_drive_unsignalized_safety.json'),
        simulation, crossing, safety, controller,
        yield_decision, sensor_decision, yield_monitor, route_monitor,
    ])
