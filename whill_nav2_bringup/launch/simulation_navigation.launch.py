from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare


def include_launch(package, *path, arguments=None, condition=None):
    return IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), *path])
        ),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )

def generate_launch_description():
    package = 'whill_nav2_bringup'
    share = FindPackageShare(package)
    mode = LaunchConfiguration('localization_mode')
    nav2_params = LaunchConfiguration('nav2_params_file')
    abnormality_params = LaunchConfiguration('abnormality_params_file')
    velocity_params = LaunchConfiguration('velocity_command_manager_params_file')

    # ==========================================================
    # Simulation topic remapping
    # ==========================================================

    simulation_remappings = [
        ('/ouster/points', '/sim/lidar/points'),
        ('/urg_front/scan', '/sim/urg_front/scan'),
        ('/urg_left/scan', '/sim/urg_left/scan'),
        ('/urg_right/scan', '/sim/urg_right/scan'),
    ]

    remap_actions = [
        SetRemap(src=src, dst=dst)
        for src, dst in simulation_remappings
    ]

    # ==========================================================
    # Simulation inputs and static TF
    # ==========================================================
    static_tf = include_launch(
        package, 'launch', 'components', 'static_tf.launch.py',
        arguments={'simulation': 'true'},
    )
    simulation_adapter = Node(
        package=package,
        executable='simulation_input_adapter.py',
        name='simulation_input_adapter',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ==========================================================
    # Local odometry estimation
    # ==========================================================
    slam = include_launch(
        package, 'launch', 'components', 'localization', 'slam.launch.py',
        arguments={
            'use_sim_time': 'true',
            'prior_3d_map': '',
            'fast_lio_config_path': 'fast_lio_config_path',
            'fast_lio_config_file': 'os2_64_whill_sim.yaml',
        },
        condition=LaunchConfigurationEquals('localization_mode', 'slam'),
    )
    ekf = include_launch(
        package, 'launch', 'components', 'localization', 'ekf.launch.py',
        arguments={
            'simulation': 'true',
            'use_sim_time': 'true',
        },
        condition=LaunchConfigurationEquals('localization_mode', 'ekf'),
    )

    # ==========================================================
    # Obstacle filters
    # ==========================================================
    obstacle_filters = [
        include_launch(
            'lidar_obstacle_filter', 'launch', filename,
            arguments={'use_sim_time': 'true'},
        )
        for filename in (
            'ouster_obstacle_filter.launch.py',
            'urg_front_obstacle_filter.launch.py',
            'urg_side_obstacle_filter.launch.py',
        )
    ]

    # ==========================================================
    # System health and safety monitoring
    # ==========================================================
    system_health_monitor = Node(
        package='robot_system_monitor',
        executable='system_health_monitor.py',
        name='system_health_monitor',
        output='screen',
        parameters=[
            abnormality_params,
            {
                'localization_mode': mode,
                'use_sim_time': True,
            },
        ],
    )

    navigation_safety_controller = Node(
        package='robot_system_monitor',
        executable='navigation_safety_controller.py',
        name='navigation_safety_controller',
        output='screen',
        parameters=[
            abnormality_params,
            {
                'localization_mode': mode,
                'use_prior_map': False,
                'use_sim_time': True
            },
        ],
    )

    # ==========================================================
    # Velocity command management
    # ==========================================================
    velocity_command_manager = Node(
        package='velocity_command_manager',
        executable='velocity_command_manager.py',
        name='velocity_command_manager',
        output='screen',
        parameters=[
            velocity_params,
            abnormality_params,
            {
                'use_sim_time': True,
                'output_topic': '/sim/cmd_vel',
            },
        ],
    )

    # ==========================================================
    # Nav2 navigation without a prior map
    # ==========================================================
    navigation = include_launch(
        package, 'launch', 'components', 'whill_navigation.launch.py',
        arguments={
            'params_file': nav2_params,
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_global_planner': 'true',
        },
    )

    # ==========================================================
    # Visualization
    # ==========================================================
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution([
            share, 'rviz', 'local_navigation.rviz',
        ])],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # ==========================================================
    # Launch sequence
    # ==========================================================
    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_mode',
            default_value='slam',
            choices=['slam', 'ekf'],
        ),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=PathJoinSubstitution([
                share, 'config', 'nav2_exploration_params.yaml',
            ]),
        ),
        DeclareLaunchArgument(
            'abnormality_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('robot_system_monitor'),
                'config', 'abnormality_params.yaml',
            ]),
        ),
        DeclareLaunchArgument(
            'velocity_command_manager_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('velocity_command_manager'),
                'config', 'velocity_command_manager_params.yaml',
            ]),
        ),
        DeclareLaunchArgument('use_rviz', default_value='true'),

        *remap_actions,
        static_tf,
        simulation_adapter,

        TimerAction(period=5.0, actions=[
            slam,
            ekf,
        ]),

        TimerAction(period=10.0, actions=[
            *obstacle_filters,
            system_health_monitor,
            navigation_safety_controller,
            velocity_command_manager,
            navigation,
        ]),

        TimerAction(period=13.0, actions=[
            rviz,
        ]),
    ])
