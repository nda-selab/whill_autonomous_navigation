from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include_launch(package, *path, arguments=None, condition=None):
    return IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), *path])
        ),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def create_local_costmap(context):
    # Load the existing Nav2 costmap parameters.
    params_file = Path(
        LaunchConfiguration('nav2_params_file').perform(context)
    )
    config = yaml.safe_load(params_file.read_text(encoding='utf-8'))
    params = config['local_costmap']['local_costmap']['ros__parameters']

    # Configure a map-independent rolling costmap.
    params['use_sim_time'] = False
    params['global_frame'] = 'odom'
    params['robot_base_frame'] = 'base_link'
    params['rolling_window'] = True

    # Remove the prior-map dependency.
    params['plugins'] = [
        plugin for plugin in params['plugins']
        if plugin != 'static_layer'
    ]
    params.pop('static_layer', None)

    costmap = Node(
        package='nav2_costmap_2d',
        executable='nav2_costmap_2d',
        output='screen',
        parameters=[params],
    )

    costmap_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_costmap',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['/costmap/costmap'],
            'bond_timeout': 0.0,
        }],
    )

    return [costmap, costmap_lifecycle]


def generate_launch_description():
    package = 'whill_nav2_bringup'
    share = FindPackageShare(package)
    mode = LaunchConfiguration('localization_mode')

    # ==========================================================
    # Sensors and static TF
    # ==========================================================
    static_tf = include_launch(package, 'launch', 'components', 'static_tf.launch.py')
    ouster = include_launch(package, 'launch', 'components', 'os2_64.launch.py')
    urg = include_launch(package, 'launch', 'components', 'urg.launch.py')
    whill_driver = include_launch(
        'whill_bringup', 'launch', 'whill_launch.py',
        condition=LaunchConfigurationEquals('localization_mode', 'ekf'),
    )

    # ==========================================================
    # Local odometry estimation
    # ==========================================================
    slam = include_launch(
        package, 'launch', 'components', 'localization', 'slam.launch.py',
        arguments={
            'use_sim_time': 'false',
            'prior_3d_map': '',
        },
        condition=LaunchConfigurationEquals('localization_mode', 'slam'),
    )

    ekf = include_launch(
        package, 'launch', 'components', 'localization', 'ekf.launch.py',
        arguments={'use_sim_time': 'false'},
        condition=LaunchConfigurationEquals('localization_mode', 'ekf'),
    )

    # ==========================================================
    # Obstacle filters
    # ==========================================================
    obstacle_filters = [
        include_launch(
            'lidar_obstacle_filter', 'launch', filename,
            arguments={'use_sim_time': 'false'},
        )
        for filename in (
            'ouster_obstacle_filter.launch.py',
            'urg_front_obstacle_filter.launch.py',
            'urg_side_obstacle_filter.launch.py',
        )
    ]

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
                share, 'config', 'nav2_params.yaml',
            ]),
        ),
        DeclareLaunchArgument('use_rviz', default_value='true'),

        static_tf,
        whill_driver,
        ouster,
        urg,

        TimerAction(period=5.0, actions=[
            slam,
            ekf,
        ]),

        TimerAction(period=10.0, actions=[
            *obstacle_filters,
            OpaqueFunction(function=create_local_costmap),
        ]),

        TimerAction(period=13.0, actions=[
            rviz,
        ]),
    ])