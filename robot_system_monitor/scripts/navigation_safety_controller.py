#!/usr/bin/env python3
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from robot_system_monitor.health import RobotMotionMonitor, ImuHealthGate, StampedInputGate
from robot_system_monitor.safety_client import TOPIC, STATUS, safety_qos
from robot_system_monitor.timing_parameters import declare_required_float
from robot_system_monitor.abnormality_detection import (SafetyPolicy, costmap_failure_reasons, wheel_twist_failure_reason)


class CostmapHealthGate:
    def __init__(self, node, timeout=0.8):
        self.node, self.timeout, self.latest = node, timeout, None
        self.subscription = node.create_subscription(
            Costmap, '/local_costmap/costmap_raw', self.callback, safety_qos())

    def callback(self, msg):
        self.latest = (time.monotonic(), msg)

    def failure_reasons(self):
        if self.latest is None:
            return ['local costmap not received']
        received, msg = self.latest
        return costmap_failure_reasons(
            msg,
            received,
            Time.from_msg(msg.header.stamp).nanoseconds,
            time.monotonic(),
            self.node.get_clock().now().nanoseconds,
            self.timeout,
        )


class NavigationSafetyController(Node):
    def __init__(self):
        super().__init__('navigation_safety_controller')
        self.mode = self.declare_parameter('localization_mode', 'slam').value
        self.epoch, self.sequence = uuid.uuid4().hex, 0
        self.last_reasons = None
        self.last_state = None
        sensor_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        odom_timeout = declare_required_float(self, 'odom_timeout_sec')
        imu_timeout = declare_required_float(self, 'imu_timeout_sec')
        wheel_odom_timeout = declare_required_float(self, 'wheel_odom_timeout_sec')
        obstacle_timeout = declare_required_float(self, 'obstacle_timeout_sec')
        costmap_timeout = declare_required_float(self, 'costmap_timeout_sec')
        odometry = RobotMotionMonitor(self, timeout=odom_timeout)
        wheel = StampedInputGate(self, Odometry, '/wheel_odom', wheel_twist_failure_reason, timeout=wheel_odom_timeout)
        imu = ImuHealthGate(self, timeout=imu_timeout)
        obstacles = tuple(
            StampedInputGate(
                self, PointCloud2, topic,
                lambda msg, frame=frame: (
                    None if msg.header.frame_id == frame
                    else 'unexpected obstacle frame'
                ),
                    timeout=obstacle_timeout,
                    qos=sensor_qos
                )
                for topic, frame in (
                    ('/ouster/obstacles', 'os_lidar'),
                    ('/urg_front/obstacles', 'laser_front'),
                    ('/urg_left/obstacles', 'base_footprint'),
                    ('/urg_right/obstacles', 'base_footprint')
                )
            )
        costmap = CostmapHealthGate(self, timeout=costmap_timeout)
        gates = [odometry, wheel, imu, *obstacles, costmap]
        self.policy = SafetyPolicy(gates)
        self.publisher = self.create_publisher(DiagnosticArray, TOPIC, safety_qos())
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.publish_health, clock=self.clock)

    def publish_health(self):
        decision = self.policy.evaluate()
        reasons = decision.reasons
        healthy = decision.permitted
        self.sequence += 1
        if decision.state != self.last_state:
            if decision.state == 'degraded':
                self.get_logger().warning('Navigation health warning: ' + '; '.join(decision.warnings))
            elif decision.state == 'normal' and self.last_state == 'degraded':
                self.get_logger().info('Navigation health restored')
            self.last_state = decision.state
        if reasons != self.last_reasons:
            if healthy:
                self.get_logger().info('Navigation safety healthy')
            elif self.last_reasons is None or not self.last_reasons:
                self.get_logger().warning('; '.join(reasons))
            self.last_reasons = reasons
        status = DiagnosticStatus(name=STATUS, hardware_id='whill_navigation',
            level=DiagnosticStatus.OK if healthy else DiagnosticStatus.ERROR,
            message='ok' if healthy else '; '.join(reasons),
            values=[KeyValue(key=k, value=str(v)) for k, v in {
                'epoch': self.epoch,
                'fault_generation': decision.fault_generation,
                'sequence': self.sequence,
                'localization_mode': self.mode,
                'safety_state': decision.state,
                'warnings': '; '.join(decision.warnings)}.items()])
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = NavigationSafetyController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
