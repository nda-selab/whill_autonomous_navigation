from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    simulation = LaunchConfiguration('simulation')
    use_sim_time = ParameterValue(simulation, value_type=bool)

    base_link_to_os_sensor = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_link_to_os_sensor',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.00',
            '--y', '0.00',
            '--z', '0.70',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'os_sensor',
        ]
    )

    base_link_to_camera_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_link_to_camera_link',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.50',
            '--y', '-0.04',
            '--z', '0.20',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'camera_link',
        ]
    )

    base_link_to_base_footprint = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_link_to_base_footprint',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '-0.13',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'base_footprint',
        ],
    )

    # 各URGの取り付け位置（x, y, z, roll, pitch, yaw）
    urg_mounts = {
        'laser_front': (0.70, 0.00, 0.05, 0.0, 0.0, 0.0),
        'laser_left':  (0.40, 0.30, 0.30, 0.0, 1.57079632679, 1.57079632679),
        'laser_right': (0.40, -0.30, 0.30, 0.0, 1.57079632679, -1.57079632679),
    }

    urg_tfs = []
    for frame, (x, y, z, roll, pitch, yaw) in urg_mounts.items():
        urg_tfs.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'static_tf_{frame}',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '--x', str(x),
                '--y', str(y),
                '--z', str(z),
                '--roll', str(roll),
                '--pitch', str(pitch),
                '--yaw', str(yaw),
                '--frame-id', 'base_link',
                '--child-frame-id', frame,
            ],
        ))

    # Simulation-specific Ouster transforms
    sim_ouster_tfs = []

    for frame, z in [('os_imu', 0.0), ('os_lidar', 0.08)]:
        sim_ouster_tfs.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'static_tf_{frame}',
            condition=IfCondition(simulation),
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', str(z),
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'os_sensor',
                '--child-frame-id', frame,
            ],
        ))

    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='false'),
        base_link_to_os_sensor,
        base_link_to_camera_link,
        base_link_to_base_footprint,
        *urg_tfs,
        *sim_ouster_tfs,
    ])
