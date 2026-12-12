from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition, LaunchConfigurationEquals
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include_launch(package, *path, arguments=None, condition=None):
    return IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), *path])
        ),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )

def validate_mode(context):
    simulation = LaunchConfiguration('simulation').perform(context)
    mode = LaunchConfiguration('localization_mode').perform(context)
    if simulation == 'true' and mode != 'ekf':
        raise RuntimeError(
            'Simulation currently requires localization_mode:=ekf'
        )
    return []

def generate_launch_description():
    package = 'whill_nav2_bringup'
    share = FindPackageShare(package)
    simulation = LaunchConfiguration('simulation')
    mode = LaunchConfiguration('localization_mode')
    use_sim_time = ParameterValue(simulation, value_type=bool)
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
        ('/whill/controller/cmd_vel', '/sim/cmd_vel'),
    ]

    remap_actions = [
        SetRemap(
            src=src,
            dst=dst,
            condition=IfCondition(simulation),
        )
        for src, dst in simulation_remappings
    ]

    # ==========================================================
    # WHILL, sensors and static TF
    # ==========================================================
    whill_driver = include_launch(
        'whill_bringup', 'launch', 'whill_launch.py',
        condition=UnlessCondition(simulation),
    )
    static_tf = include_launch(
        package, 'launch', 'components', 'static_tf.launch.py',
        arguments={'simulation': simulation},
    )
    ouster = include_launch(
        package, 'launch', 'components', 'os2_64.launch.py',
        condition=UnlessCondition(simulation),
    )
    urg = include_launch(
        package, 'launch', 'components', 'urg.launch.py',
        condition=UnlessCondition(simulation),
    )
    simulation_adapter = Node(
        package=package,
        executable='simulation_input_adapter.py',
        name='simulation_input_adapter',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(simulation),
    )

    # ==========================================================
    # Local odometry estimation
    # ==========================================================
    slam = include_launch(
        package, 'launch', 'components', 'localization', 'slam.launch.py',
        arguments={
            'use_sim_time': simulation,
            'prior_3d_map': '',
        },
        condition=LaunchConfigurationEquals('localization_mode', 'slam'),
    )

    ekf = include_launch(
        package, 'launch', 'components', 'localization', 'ekf.launch.py',
        arguments={
            'simulation': simulation,
            'use_sim_time': simulation,
        },
        condition=LaunchConfigurationEquals('localization_mode', 'ekf'),
    )

    # ==========================================================
    # Obstacle filters
    # ==========================================================
    obstacle_filters = [
        include_launch(
            'lidar_obstacle_filter', 'launch', filename,
            arguments={'use_sim_time': simulation},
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
                'use_sim_time': use_sim_time,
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
                'use_sim_time': use_sim_time,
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
            {'use_sim_time': use_sim_time},
        ],
    )

    # ==========================================================
    # Nav2 navigation without a prior map
    # ==========================================================
    navigation = include_launch(
        package, 'launch', 'components', 'whill_navigation.launch.py',
        arguments={
            'params_file': nav2_params,
            'use_sim_time': simulation,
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
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # ==========================================================
    # Launch sequence
    # ==========================================================
    return LaunchDescription([
        DeclareLaunchArgument(
            'simulation',
            default_value='false',
            choices=['true', 'false'],
        ),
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

        OpaqueFunction(function=validate_mode),
        *remap_actions,

        whill_driver,
        static_tf,
        ouster,
        urg,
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
