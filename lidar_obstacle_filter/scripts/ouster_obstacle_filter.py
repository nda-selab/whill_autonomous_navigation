#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from ouster_filter_core import OusterConfig, extract_obstacles


class OusterObstacleFilter(Node):
    def __init__(self):
        super().__init__('ouster_obstacle_filter')

        defaults = OusterConfig()
        values = {
            name: self.declare_parameter(name, value).value
            for name, value in vars(defaults).items()
        }
        self.cfg = OusterConfig(**values)

        if not (
            0 < self.cfg.min_range < self.cfg.marking_max_range
            and self.cfg.marking_min_z <= self.cfg.marking_max_z
        ):
            raise ValueError('Invalid Ouster filter parameters')

        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.marking_pub = self.create_publisher(
            PointCloud2, '/ouster/obstacles', output_qos)
        self.subscription = self.create_subscription(
            PointCloud2, '/ouster/points', self.process_cloud, input_qos)

    def process_cloud(self, msg):
        self.get_logger().info(
            f'Input: {msg.width * msg.height} points, '
            f'frame={msg.header.frame_id}',
            throttle_duration_sec=5.0)
        
        if msg.header.frame_id != 'os_lidar':
            self.get_logger().error(
                f'Unexpected point cloud frame: {msg.header.frame_id}')
            return

        try:
            data = point_cloud2.read_points(
                msg, field_names=['x', 'y', 'z'], skip_nans=False)
            xyz = np.column_stack(
                (data['x'], data['y'], data['z'])
            ).astype(np.float32, copy=False)

            obstacles = extract_obstacles(xyz, self.cfg)
            output = point_cloud2.create_cloud_xyz32(msg.header, obstacles)
            self.marking_pub.publish(output)
            self.get_logger().info(
                f'Output: {output.width} obstacle points',
                throttle_duration_sec=5.0)            

        except Exception as error:
            self.get_logger().error(
                f'Point cloud processing failed: '
                f'{type(error).__name__}: {error}')
            raise


def main(args=None):
    rclpy.init(args=args)
    node = OusterObstacleFilter()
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