#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, LaserScan


def diagonal_covariance(stddev):
    size = len(stddev)
    covariance = [0.0] * (size * size)
    for i, sigma in enumerate(stddev):
        covariance[i * size + i] = sigma ** 2
    return covariance


class SimulationInputAdapter(Node):
    def __init__(self):
        super().__init__('simulation_input_adapter')

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/ouster/imu', qos_profile_sensor_data)
        self.lidar_pub = self.create_publisher(PointCloud2, '/ouster/points', qos_profile_sensor_data)

        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/sim/odom', self.on_odometry, qos_profile_sensor_data)
        self.imu_sub = self.create_subscription(Imu, '/sim/imu', self.on_imu, qos_profile_sensor_data)
        self.lidar_sub = self.create_subscription(PointCloud2, '/sim/lidar/points', self.on_lidar, qos_profile_sensor_data)

        # URG scan relay
        self.urg_pubs = {}
        self.urg_subs = {}
        for position in ('front', 'left', 'right'):
            self.urg_pubs[position] = self.create_publisher(LaserScan, f'/urg_{position}/scan', qos_profile_sensor_data)
            self.urg_subs[position] = self.create_subscription(LaserScan, f'/sim/urg_{position}/scan', lambda msg, p=position: self.on_urg(msg, p), qos_profile_sensor_data)

        # Covariance
        self.twist_covariance = diagonal_covariance([0.02, 0.02, 0.10, 0.10, 0.10, 0.02])
        self.gyro_covariance = diagonal_covariance([0.01, 0.01, 0.01])
        self.accel_covariance = diagonal_covariance([0.05, 0.05, 0.05])

    def on_odometry(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            self.get_logger().error(
                'Unexpected simulation odometry frame',
                throttle_duration_sec=5.0)
            return

        twist = msg.twist.twist
        values = [
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
        ]

        if not all(math.isfinite(v) for v in values):
            return

        msg.twist.covariance = self.twist_covariance
        self.odom_pub.publish(msg)

    def on_imu(self, msg):
        if msg.header.frame_id != 'os_imu':
            self.get_logger().error(
                'Unexpected simulation IMU frame',
                throttle_duration_sec=5.0)
            return

        values = [
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        ]

        if not all(math.isfinite(v) for v in values):
            return

        msg.angular_velocity_covariance = self.gyro_covariance
        msg.linear_acceleration_covariance = self.accel_covariance

        self.imu_pub.publish(msg)

    def on_lidar(self, msg):
        if msg.header.frame_id != 'os_lidar':
            self.get_logger().error(
                'Unexpected simulation LiDAR frame',
                throttle_duration_sec=5.0)
            return

        self.lidar_pub.publish(msg)

    def on_urg(self, msg, position):
        expected_frame = f'laser_{position}'

        if msg.header.frame_id != expected_frame:
            self.get_logger().error(
                f'Unexpected simulation URG frame: {msg.header.frame_id}',
                throttle_duration_sec=5.0)
            return

        self.urg_pubs[position].publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SimulationInputAdapter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
