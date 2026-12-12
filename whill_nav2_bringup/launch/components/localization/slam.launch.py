from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

def generate_launch_description():

    # FAST-LIO2
    fast_lio2 = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('fast_lio'),
                'launch',
                'mapping.launch.py',
            ])
        ),
        launch_arguments={
            'config_path': LaunchConfiguration('fast_lio_config_path'),
            'config_file': LaunchConfiguration('fast_lio_config_file'),
            'rviz': 'false',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    # odom -> base_link
    odom_to_base_link = Node(
        package='whill_nav2_bringup',
        executable='odom_to_base_link.py',
        name='odom_to_base_link',
        output='screen',
        parameters=[{
            'input_topic': '/Odometry',
            'output_topic': '/odom_nav',
            'base_frame': 'base_link',
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'),
                value_type=bool,
            ),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
        ),
        DeclareLaunchArgument(
            'prior_3d_map',
            description='Absolute path to the prior 3D map',
        ),
        DeclareLaunchArgument(
            'fast_lio_config_path',
            default_value=PathJoinSubstitution([
                FindPackageShare('fast_lio'), 'config',
            ]),
        ),
        DeclareLaunchArgument(
            'fast_lio_config_file',
            default_value='os2_64_whill.yaml',
        ),

        fast_lio2,
        odom_to_base_link,
    ])
