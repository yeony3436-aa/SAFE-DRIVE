"""Launch the compact intersection, traffic signal, and selected ego route."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    route_file = PathJoinSubstitution([
        FindPackageShare('safe_drive_control'), 'config', LaunchConfiguration('route_config')
    ])
    world = PathJoinSubstitution([
        FindPackageShare('safe_drive_sim'), 'worlds', LaunchConfiguration('world_file')
    ])
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('safe_drive_sim'), 'launch', 'simulation.launch.py'
        ])),
        launch_arguments={
            'world': world,
            'gui': LaunchConfiguration('gui'),
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_yaw': LaunchConfiguration('spawn_yaw'),
        }.items(),
    )
    controller = Node(
        package='safe_drive_control',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[
            route_file,
            PathJoinSubstitution([
                FindPackageShare('safe_drive_control'), 'config',
                'signal_controller.yaml'
            ]),
            {'stop_on_pedestrian_contact': ParameterValue(
                LaunchConfiguration('stop_on_contact'), value_type=bool),
             'pedestrian_stop_enabled': ParameterValue(
                LaunchConfiguration('pedestrian_stop'), value_type=bool),
             'pedestrian_stop_margin': ParameterValue(
                 LaunchConfiguration('pedestrian_stop_margin'), value_type=float),
             'signal_source': LaunchConfiguration('signal_source'),
             'yellow_policy': LaunchConfiguration('yellow_policy'),
             'yellow_comfort_deceleration': ParameterValue(
                 LaunchConfiguration('yellow_comfort_deceleration'), value_type=float),
             'stop_line_margin': ParameterValue(PythonExpression([
                 "1.6 if '", LaunchConfiguration('signal_source'),
                 "' == 'camera' else 1.3",
             ]), value_type=float)},
        ],
    )
    camera_signal = Node(
        package='safe_drive_control', executable='sensor_perception',
        name='camera_signal_perception', output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('signal_source'), "' == 'camera'",
        ])),
        parameters=[{'use_sim_time': True, 'mode': 'signal'}],
    )
    signal = Node(
        package='safe_drive_scenario',
        executable='traffic_signal',
        name='traffic_signal',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('safe_drive_scenario'), 'config', 'traffic_signal.yaml'
            ]),
            {'fixed_state': ParameterValue(
                LaunchConfiguration('fixed_state'), value_type=str),
             'red_seconds': ParameterValue(
                 LaunchConfiguration('red_seconds'), value_type=float),
             'yellow_seconds': ParameterValue(
                 LaunchConfiguration('yellow_seconds'), value_type=float),
             'yellow_trigger_distance': ParameterValue(
                 LaunchConfiguration('yellow_trigger_distance'), value_type=float),
             'all_red_seconds': ParameterValue(
                 LaunchConfiguration('all_red_seconds'), value_type=float),
             # Only the connected world has north-south signal faces.
             'cross_street_lamps': ParameterValue(PythonExpression([
                 "'", LaunchConfiguration('world_file'),
                 "' == 'connected_road.world'"]), value_type=bool)},
        ],
    )
    dilemma_monitor = Node(
        package='safe_drive_safety', executable='dilemma_monitor',
        name='dilemma_monitor', output='screen',
        condition=IfCondition(PythonExpression([
            LaunchConfiguration('yellow_trigger_distance'), ' > 0'])),
        parameters=[{'use_sim_time': True,
                     'output_file': LaunchConfiguration('dilemma_result_file')}],
    )
    route_monitor = Node(
        package='safe_drive_safety',
        executable='route_monitor',
        name='route_monitor',
        output='screen',
        parameters=[{
            'route_file': route_file,
            'output_file': LaunchConfiguration('result_file'),
            'require_full_route_progress': ParameterValue(
                LaunchConfiguration('require_full_route_progress'),
                value_type=bool),
        }],
    )
    lane_monitor = Node(
        package='safe_drive_safety',
        executable='connected_lane_monitor',
        name='connected_lane_monitor',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('world_file'),
            "' == 'connected_road.world'",
        ])),
        parameters=[{
            'markings_file': PathJoinSubstitution([
                FindPackageShare('safe_drive_sim'), 'config',
                'connected_road_markings.json',
            ]),
            'output_file': LaunchConfiguration('lane_result_file'),
        }],
    )
    red_stop_monitor = Node(
        package='safe_drive_safety',
        executable='red_stop_monitor',
        name='red_stop_monitor',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('fixed_state'), "' == 'RED' or '",
            LaunchConfiguration('monitor_red_stop'), "' == 'true'",
        ])),
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('safe_drive_safety'), 'config',
                'red_stop_monitor.yaml'
            ]),
            {'output_file': LaunchConfiguration('red_result_file')},
        ],
    )
    crossing_condition = IfCondition(LaunchConfiguration('pedestrian'))
    crossing = Node(
        package='safe_drive_scenario',
        executable='signal_crossing',
        name='signal_crossing',
        output='screen',
        condition=crossing_condition,
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('safe_drive_scenario'), 'config',
                LaunchConfiguration('crossing_config')
            ]),
            {
                'pedestrian_model': PathJoinSubstitution([
                    FindPackageShare('safe_drive_scenario'), 'models',
                    'pedestrian', 'model.sdf'
                ]),
                'output_file': LaunchConfiguration('pedestrian_result_file'),
            },
        ],
    )
    crossing_safety = Node(
        package='safe_drive_safety',
        executable='safety_monitor',
        name='safety_monitor',
        output='screen',
        condition=IfCondition(LaunchConfiguration('pedestrian')),
        parameters=[{
            'use_sim_time': True,
            'safety_config': PathJoinSubstitution([
                FindPackageShare('safe_drive_safety'), 'config', 'safety.yaml'
            ]),
            'output_file': LaunchConfiguration('pedestrian_safety_file'),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'stop_on_contact', default_value='false',
            description='Demo option: ego stops and holds after pedestrian contact'),
        DeclareLaunchArgument('signal_source', default_value='state',
                              description='state or camera; camera uses image pixels.'),
        # Since 2026-11-17 the default is the dressed connected map: a road grid
        # with this signal at its centre plus a separate straight road to the
        # south. signal_intersection.world (the generator source with a 390 m
        # approach) remains selectable.
        DeclareLaunchArgument('world_file', default_value='connected_road.world',
                              description='World file in safe_drive_sim/worlds.'),
        DeclareLaunchArgument('spawn_x', default_value='-27.0'),
        DeclareLaunchArgument('spawn_y', default_value='-1.75'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('pedestrian', default_value='false'),
        DeclareLaunchArgument('pedestrian_stop', default_value='false'),
        DeclareLaunchArgument('pedestrian_stop_margin', default_value='0.6'),
        DeclareLaunchArgument('require_full_route_progress',
                              default_value='false'),
        DeclareLaunchArgument('crossing_config',
                              default_value='signal_crossing.yaml'),
        DeclareLaunchArgument(
            'pedestrian_result_file',
            default_value='/tmp/safe_drive_signal_crossing.json',
        ),
        DeclareLaunchArgument(
            'pedestrian_safety_file',
            default_value='/tmp/safe_drive_signal_safety.json',
        ),
        DeclareLaunchArgument(
            # The grid-tuned right loop replaces right_turn.yaml as the default.
            # right_turn.yaml and left_turn.yaml were tuned for the 390 m
            # approach of signal_intersection.world (spawn_x:=-210) and enter
            # the turn too fast from a grid start.
            'route_config', default_value='connected_right_loop.yaml',
            description=(
                'Controller route file: connected_right_loop.yaml, '
                'connected_left_loop.yaml, connected_straight_loop.yaml, '
                'fast_straight.yaml, straight_track.yaml (with spawn_x:=-230 '
                'spawn_y:=-101.75), or right_turn.yaml/left_turn.yaml with '
                'world_file:=signal_intersection.world spawn_x:=-210.'
            ),
        ),
        DeclareLaunchArgument(
            'result_file', default_value='/tmp/safe_drive_route_result.json',
            description='JSON result path for route completion and corridor measurement.',
        ),
        DeclareLaunchArgument(
            'lane_result_file', default_value='/tmp/safe_drive_lane_lines.json',
            description='JSON painted-line result for the connected road.',
        ),
        DeclareLaunchArgument(
            'red_result_file', default_value='/tmp/safe_drive_red_stop.json',
            description='JSON stop-line result path when fixed_state is RED.',
        ),
        DeclareLaunchArgument(
            'fixed_state', default_value='',
            description='RED or GREEN for a fixed validation run; empty cycles.',
        ),
        DeclareLaunchArgument(
            'monitor_red_stop', default_value='false',
            description='Measure an initial stop during a cycling signal.',
        ),
        DeclareLaunchArgument('red_seconds', default_value='12.0'),
        DeclareLaunchArgument('yellow_seconds', default_value='3.0'),
        DeclareLaunchArgument(
            'yellow_trigger_distance', default_value='-1.0',
            description='Positive: turn yellow when the ego front is this far '
                        'before the stop line (dilemma-zone experiment).'),
        DeclareLaunchArgument('all_red_seconds', default_value='1.0'),
        DeclareLaunchArgument(
            'yellow_policy', default_value='stop',
            description="stop treats yellow as red; dilemma decides once at onset."),
        DeclareLaunchArgument('yellow_comfort_deceleration', default_value='3.0'),
        DeclareLaunchArgument('dilemma_result_file',
                              default_value='/tmp/safe_drive_dilemma.json'),
        simulation,
        signal,
        camera_signal,
        controller,
        route_monitor,
        lane_monitor,
        red_stop_monitor,
        dilemma_monitor,
        crossing,
        crossing_safety,
    ])
