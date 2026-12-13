#!/usr/bin/env python3
import argparse
import math
import sys
import time
from collections import deque
from pathlib import Path
import rclpy
from rclpy.time import Time
from rcl_interfaces.msg import Log
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Path as NavPath
from nav2_msgs.msg import BehaviorTreeLog
from ament_index_python.packages import get_package_share_directory
from tf2_ros import Buffer, TransformListener
from navigation_client import RouteNavigator
from reference_path import reference_segment, make_path, verify_live_configuration
from route_timing import declare_route_timing, timing, route_limit
from route_velocity_command_client import VelocityCommandClient
from waypoint_route_runner import (
    RouteSafetyGate, wait_for_gate, wait_stopped,
    release_for_task, wait_nav_task, abort_motion,
    check_position_goal_checker,
)
from robot_system_monitor.safety_client import SafetyClient
from robot_system_monitor.health import WhillRouteMotionMonitor, require_healthy


class NavigationFailureMonitor:
    FAILURE_STAGES = {
        'ComputePathToPose': 'GLOBAL_PLANNING',
        'ComputePathThroughPoses': 'GLOBAL_PLANNING',
        'FollowPath': 'LOCAL_CONTROL',
    }

    def __init__(self, nav):
        self.nav = nav
        self.started_ns = None
        self.failures = []
        self.error_logs = deque(maxlen=30)
        self.subscription = nav.create_subscription(BehaviorTreeLog, '/behavior_tree_log', self.callback, 10)
        self.rosout_subscription = nav.create_subscription(Log, '/rosout', self.rosout_callback, 100)

    def reset(self):
        self.failures.clear()
        self.error_logs.clear()
        self.started_ns = self.nav.get_clock().now().nanoseconds

    def rosout_callback(self, msg):
        if self.started_ns is None or msg.level < 30:
            return
        stamp_ns = Time.from_msg(msg.stamp).nanoseconds
        if stamp_ns < self.started_ns:
            return
        if not msg.name.startswith((
                'planner_server', 'controller_server',
                'global_costmap', 'local_costmap',
                'bt_navigator', 'BehaviorTreeEngine')):
            return
        self.error_logs.append((stamp_ns, msg.name, msg.msg))

    def callback(self, msg):
        if self.started_ns is None:
            return

        if Time.from_msg(msg.timestamp).nanoseconds < self.started_ns:
            return

        for event in msg.event_log:
            stage = self.FAILURE_STAGES.get(event.node_name)

            if stage is None or event.current_status != 'FAILURE':
                continue

            self.failures.append((stage, event.node_name))

            self.nav.get_logger().error(
                f'Navigation failure: {stage}, '
                f'node={event.node_name}, '
                f'{event.previous_status} -> {event.current_status}'
            )

    def get_failure_reason(self):
        deadline = time.monotonic() + 0.3
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self.nav, timeout_sec=0.02)
        reason = ', '.join(dict.fromkeys(
            f'{stage} ({node})'
            for stage, node in self.failures
        ))
        if not reason:
            reason = 'UNKNOWN (no BT failure event received)'
        now_ns = self.nav.get_clock().now().nanoseconds
        recent_logs = [
            f'[{name}] {message}'
            for stamp, name, message in self.error_logs
            if 0 <= now_ns - stamp <= 5_000_000_000
        ]
        if recent_logs:
            reason += '\n' + '\n'.join(dict.fromkeys(recent_logs))
        else:
            reason += '\nNo recent Nav2 warning/error logs'
        return reason


def is_planning_failure(reason):
    return (
        'failed to create plan with tolerance' in reason
        or 'failed to generate a valid path' in reason
    )


def is_recoverable_failure(reason):
    return (
        ('GLOBAL_PLANNING' in reason and is_planning_failure(reason))
        or ('LOCAL_CONTROL' in reason and 'Optimizer fail to compute path' in reason)
    )


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def current_pose(nav, buffer):
    tf = buffer.lookup_transform('odom', 'base_link', Time())
    p, q = tf.transform.translation, tf.transform.rotation

    age = (
        nav.get_clock().now().nanoseconds
        - Time.from_msg(tf.header.stamp).nanoseconds
    ) * 1e-9

    if not 0.0 <= age <= 1.0:
        raise RuntimeError('Local pose is stale')

    if not all(math.isfinite(v) for v in (
            p.x, p.y, q.x, q.y, q.z, q.w)):
        raise RuntimeError('Invalid local pose')

    if abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) > 0.02:
        raise RuntimeError('Invalid local orientation')

    yaw = math.atan2(
        2.0 * (q.w*q.z + q.x*q.y),
        1.0 - 2.0 * (q.y*q.y + q.z*q.z),
    )

    return p.x, p.y, yaw


def record_pose(trajectory, pose, interval=0.25):
    if not trajectory or distance(trajectory[-1], pose) >= interval:
        trajectory.append(pose)


def return_poses(trajectory, resolution=0.10):
    points = list(reversed(trajectory))
    if len(points) < 2:
        raise RuntimeError('Insufficient trajectory for return')
    result = []
    for a, b in zip(points[:-1], points[1:]):
        if distance(a, b) <= 1e-6:
            continue
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        start = (a[0], a[1], yaw)
        target = (b[0], b[1], yaw)
        segment = reference_segment(
            start, target, resolution=resolution,
        )
        result.extend(segment[:-1])
    if not result:
        raise RuntimeError('Invalid return trajectory')
    result.append((
        points[-1][0],
        points[-1][1],
        result[-1][2],
    ))
    return result


def turn_to_heading(nav, buffer, gate, motion, manager, heading):
    pose = current_pose(nav, buffer)
    delta = normalize_angle(heading - pose[2])
    if abs(delta) <= 0.10:
        return
    nav.send_spin(delta, 30.0)
    release_for_task(nav, gate, manager)
    result = wait_nav_task(
        nav, gate, 30.0, manager,
    )
    if result != 'succeeded':
        raise RuntimeError('Heading alignment failed')
    wait_stopped(nav, gate, motion)


def check_recovery_hold(nav, buffer, gate, motion, manager):
    if not rclpy.ok():
        raise RuntimeError('ROS shutdown during recovery')
    require_healthy(gate, 'Recovery interrupted')
    if manager.safety_latched or not gate.safety.normal():
        raise RuntimeError('Safety fault during recovery')
    if not manager.hold or not motion.stopped():
        raise RuntimeError('Robot stop not maintained during recovery')
    current_pose(nav, buffer)


def recover_exploration(nav, buffer, gate, motion, manager,
                        failure_monitor, target, deadline, interval):
    manager.set_hold(True)
    remaining_time = deadline - time.monotonic()
    if remaining_time <= 0.0:
        raise RuntimeError('Exploration recovery timeout')
    wait_stopped(
        nav, gate, motion,
        timeout=min(
            remaining_time,
            timing(nav, 'stop_confirmation_timeout_sec'),
        ),
    )
    attempt = 0
    while rclpy.ok() and time.monotonic() < deadline:
        # Wait while maintaining stop hold and safety monitoring.
        wait_until = min(time.monotonic() + interval, deadline)
        while rclpy.ok() and time.monotonic() < wait_until:
            rclpy.spin_once(nav, timeout_sec=0.05)
            check_recovery_hold(nav, buffer, gate, motion, manager)
        check_recovery_hold(nav, buffer, gate, motion, manager)
        if time.monotonic() >= deadline:
            break
        # Request a new global path without releasing stop hold.
        attempt += 1
        failure_monitor.reset()
        goal_pose = make_path(nav, [target], frame_id='odom').poses[0]
        print(
            f'RECOVERY: attempt={attempt}, '
            f'time remaining={max(0.0, deadline - time.monotonic()):.1f} s',
            flush=True,
        )
        nav.send_compute_path(goal_pose)
        while rclpy.ok():
            completed = nav.task_complete()
            check_recovery_hold(nav, buffer, gate, motion, manager)
            if time.monotonic() >= deadline:
                raise RuntimeError('Exploration recovery timeout during planning')
            if completed:
                break
        check_recovery_hold(nav, buffer, gate, motion, manager)
        status = nav.result_status()
        if status == GoalStatus.STATUS_SUCCEEDED:
            path = nav.result_future.result().result.path
            if path.header.frame_id != 'odom' or not path.poses:
                raise RuntimeError('Invalid recovery path')
            if not all(
                math.isfinite(p.pose.position.x)
                and math.isfinite(p.pose.position.y)
                for p in path.poses
            ):
                raise RuntimeError('Non-finite recovery path')
            print(
                f'RECOVERY: global path available, poses={len(path.poses)}',
                flush=True,
            )
            return
        reason = failure_monitor.get_failure_reason()
        if status != GoalStatus.STATUS_ABORTED or not is_planning_failure(reason):
            raise RuntimeError(f'Non-recoverable planning failure: {reason}')
        print(f'RECOVERY: path unavailable, waiting...\n{reason}', flush=True)
    raise RuntimeError('Exploration recovery timeout')


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('--simulation', action='store_true')
    parser.add_argument('--localization-mode', choices=['slam', 'ekf'], default='slam')
    parser.add_argument('--heading-deg', type=float, default=0.0)
    parser.add_argument('--exploration-radius', type=float, default=10.0)
    parser.add_argument('--initial-speed-limit', type=float, default=0.25)
    parser.add_argument('--max-goal-time', type=float, default=600.0)
    parser.add_argument('--recovery-timeout', type=float, default=30.0)
    parser.add_argument('--recovery-interval', type=float, default=1.0)
    parser.add_argument('--recovery-progress', type=float, default=0.20)
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    if not math.isfinite(args.heading_deg):
        parser.error('Invalid heading')
    if not math.isfinite(args.exploration_radius) or not 2.0 <= args.exploration_radius <= 20.0:
        parser.error('Initial test radius must be 2-20 m')
    if not 0.0 < args.initial_speed_limit <= 0.25:
        parser.error('Initial test speed must not exceed 0.25 m/s')
    if not math.isfinite(args.max_goal_time) or args.max_goal_time <= 0.0:
        parser.error('Invalid goal timeout')
    if not math.isfinite(args.recovery_timeout) or args.recovery_timeout <= 0.0:
        parser.error('Invalid recovery timeout')
    if not math.isfinite(args.recovery_interval) or not 0.0 < args.recovery_interval < args.recovery_timeout:
        parser.error('Invalid recovery interval')
    if not math.isfinite(args.recovery_progress) or args.recovery_progress <= 0.0:
        parser.error('Invalid recovery progress')
    return args


def main():
    args = parse_args()

    print(f'Exploration heading: {args.heading_deg:.1f} deg')
    print(f'Exploration radius: {args.exploration_radius:.2f} m')
    print(f'Speed limit: {args.initial_speed_limit:.2f} m/s')

    if not args.execute:
        print('CHECK ONLY. Add --execute to enable motion.')
        return 0

    runner_config = Path(
        get_package_share_directory('nav2_waypoint_tools')
    ) / 'config' / 'waypoint_route_runner.yaml'

    abnormality_config = Path(
        get_package_share_directory('robot_system_monitor')
    ) / 'config' / 'abnormality_params.yaml'

    nav2_config = Path(
        get_package_share_directory('whill_nav2_bringup')
    ) / 'config' / 'nav2_exploration_params.yaml'

    input('Press Enter to start the exploration test: ')

    rclpy.init(args=[
        sys.argv[0], '--ros-args',
        '--params-file', str(runner_config),
        '--params-file', str(abnormality_config),
        '-p', f'use_sim_time:={str(args.simulation).lower()}',
    ])

    # Reuse the existing runner parameter namespace.
    nav = RouteNavigator(node_name='waypoint_route_runner')
    failure_monitor = NavigationFailureMonitor(nav)
    manager = None
    trajectory = []

    try:
        declare_route_timing(nav)

        controller_params = check_position_goal_checker(nav2_config)
        checker = controller_params['goal_checker_plugins'][0]
        goal_tolerance = float(
            controller_params[checker]['xy_goal_tolerance']
        )

        if not 0.0 < goal_tolerance <= 0.20:
            raise RuntimeError('Invalid test goal tolerance')

        buffer = Buffer()
        listener = TransformListener(buffer, nav, spin_thread=False)

        safety = SafetyClient(
            nav,
            timeout=timing(nav, 'safety_heartbeat_timeout_sec'),
            mode=args.localization_mode,
        )

        nav.wait_until_active(use_global_planner=True)
        verify_live_configuration(nav, None, nav2_config)
        wait_for_gate(nav, safety)

        manager = VelocityCommandClient(
            nav,
            initial_limit=args.initial_speed_limit,
            response_timeout=timing(nav, 'manager_response_timeout_sec'),
            publish_nav2_limit=True,
        )

        manager.start()

        motion = WhillRouteMotionMonitor(
            nav,
            timeout=timing(nav, 'odom_timeout_sec'),
            linear_threshold=route_limit(
                nav, 'stop_linear_speed_threshold_mps'),
            angular_threshold=route_limit(
                nav, 'stop_angular_speed_threshold_radps'),
            stable_time=timing(nav, 'stop_stable_time_sec'),
            whill_timeout=timing(nav, 'whill_state_timeout_sec'),
            motor_speed_threshold_kmh=route_limit(
                nav, 'stop_motor_speed_threshold_kmh'),
        )

        gate = RouteSafetyGate(safety, motion, manager)

        #wait_for_gate(nav, gate)
        #wait_stopped(nav, gate, motion)

        #safety.acknowledge()
        #manager.acknowledge_safety()

        # ======================================================
        # Initial pose and exploration direction
        # ======================================================
        home = current_pose(nav, buffer)
        heading = normalize_angle(
            home[2] + math.radians(args.heading_deg)
        )

        trajectory.append(home)

        print(f'Home: ({home[0]:.2f}, {home[1]:.2f})')

        turn_to_heading(nav, buffer, gate, motion, manager, heading)

        # ======================================================
        # Exploration
        # ======================================================
        start = current_pose(nav, buffer)

        target_distance = args.exploration_radius

        target = (
            home[0] + target_distance * math.cos(heading),
            home[1] + target_distance * math.sin(heading),
            heading,
        )

        # Keep the entire exploration radius inside the global map.
        if max(abs(home[0]), abs(home[1])) + target_distance + 1.0 >= 32.0:
            raise RuntimeError('Exploration area exceeds global costmap')

        goal_pose = make_path(nav, [target], frame_id='odom').poses[0]

        bt_file = Path(
            get_package_share_directory('whill_nav2_bringup')
        ) / 'config' / 'exploration_navigation.xml'

        reference_pub = nav.create_publisher(NavPath, '/exploration/reference_path', 10)
        trajectory_pub = nav.create_publisher(NavPath, '/exploration/trajectory', 10)

        print(
            f'Exploration goal: ({target[0]:.2f}, {target[1]:.2f})',
            flush=True,
        )

        recovery_deadline = None
        recovery_anchor = None
        started = time.monotonic()
        mission_deadline = started + args.max_goal_time
        last_report = started
        failure_monitor.reset()
        nav.send_pose(goal_pose, behavior_tree=str(bt_file))
        release_for_task(nav, gate, manager)
        print('EXPLORING WITH GLOBAL PLANNER AND MPPI', flush=True)

        while rclpy.ok():
            completed = nav.task_complete()
            require_healthy(gate, 'Exploration interrupted')
            if manager.safety_latched or not gate.safety.normal():
                raise RuntimeError('Safety stop latched or abnormal safety state')
            pose = current_pose(nav, buffer)
            record_pose(trajectory, pose)
            radius = distance(home, pose)
            remaining = distance(pose, target)
            now = time.monotonic()
            if now >= mission_deadline:
                manager.set_hold(True)
                raise RuntimeError('Exploration timeout')
            if recovery_deadline is not None:
                if now >= recovery_deadline:
                    manager.set_hold(True)
                    raise RuntimeError('Exploration recovery timeout: no progress')
                if recovery_anchor - remaining >= args.recovery_progress:
                    print('RECOVERY COMPLETED: exploration progress restored', flush=True,)
                    recovery_deadline = None
                    recovery_anchor = None
            if now - last_report >= 1.0:
                print(
                    f'Exploring: {radius:.2f} / '
                    f'goal remaining={remaining:.2f} m',
                    flush=True,
                )
                trajectory_pub.publish(make_path(nav, trajectory, frame_id='odom'))
                last_report = now
            if completed:
                manager.set_hold(True)
                status = nav.result_status()
                if status == GoalStatus.STATUS_SUCCEEDED:
                    break
                reason = failure_monitor.get_failure_reason()
                if status != GoalStatus.STATUS_ABORTED or not is_recoverable_failure(reason):
                    raise RuntimeError(
                        f'Non-recoverable exploration failure: '
                        f'status={status}, reason={reason}'
                    )
                # Start a recovery window only after the first failure.
                if recovery_deadline is None:
                    recovery_deadline = min(
                        time.monotonic() + args.recovery_timeout,
                        mission_deadline,
                    )
                    recovery_anchor = remaining
                nav.get_logger().warning(
                    f'Exploration interrupted: {reason}, '
                    f'remaining={remaining:.3f} m'
                )
                # Maintain stop hold and search for a new global path.
                recover_exploration(
                    nav, buffer, gate, motion, manager,
                    failure_monitor, target,
                    recovery_deadline, args.recovery_interval,
                )
                check_recovery_hold(nav, buffer, gate, motion, manager)
                if time.monotonic() >= recovery_deadline:
                    raise RuntimeError('Exploration recovery timeout')
                # Restart navigation toward the original exploration goal.
                goal_pose = make_path(nav, [target], frame_id='odom').poses[0]
                failure_monitor.reset()
                nav.send_pose(goal_pose, behavior_tree=str(bt_file))
                check_recovery_hold(nav, buffer, gate, motion, manager)
                if time.monotonic() >= recovery_deadline:
                    raise RuntimeError('Exploration recovery timeout')
                release_for_task(nav, gate, manager)
                print('EXPLORATION RETRY STARTED', flush=True)
                continue
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown')
        wait_stopped(nav, gate, motion)
        final_pose = current_pose(nav, buffer)
        record_pose(trajectory, final_pose, interval=0.001)
        goal_error = distance(final_pose, target)
        if goal_error > 0.20:
            raise RuntimeError(
                f'Exploration goal error: {goal_error:.3f} m'
            )
        print(
            f'Exploration completed: '
            f'radius={distance(home, final_pose):.2f} m, '
            f'goal error={goal_error:.3f} m',
            flush=True,
        )

        # ======================================================
        # Return to home
        # ======================================================
        poses = return_poses(trajectory)

        turn_to_heading(
            nav, buffer, gate, motion, manager, poses[0][2],
        )

        path = make_path(nav, poses, frame_id='odom')

        reference_pub.publish(path)
        trajectory_pub.publish(
            make_path(nav, trajectory, frame_id='odom')
        )

        nav.send_path(path, checker)
        release_for_task(nav, gate, manager)

        print('RETURNING', flush=True)

        started = time.monotonic()
        last_report = started

        while rclpy.ok():
            completed = nav.task_complete()

            require_healthy(gate, 'Return interrupted')

            if manager.safety_latched:
                raise RuntimeError('Safety stop latched')

            pose = current_pose(nav, buffer)
            radius = distance(home, pose)

            if time.monotonic() - last_report >= 1.0:
                print(f'Returning: remaining {radius:.2f} m', flush=True)
                last_report = time.monotonic()

            if completed:
                manager.set_hold(True)
                status = nav.result_status()
                if status != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError(
                        f'Return path failed: status={status}, '
                        f'remaining={radius:.3f} m, '
                        f'pose=({pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.3f})'
                    )
                break

            if time.monotonic() - started >= args.max_goal_time:
                raise RuntimeError('Return timeout')

        if not rclpy.ok():
            raise RuntimeError('ROS shutdown')

        wait_stopped(nav, gate, motion)

        pose = current_pose(nav, buffer)
        error = distance(home, pose)

        if error > 0.50:
            raise RuntimeError(f'Return position error: {error:.3f} m')

        print(f'COMPLETED: return error = {error:.3f} m')
        return 0

    except (Exception, KeyboardInterrupt) as error:
        nav.get_logger().error(f'Exploration aborted: {error}')
        return 1

    finally:
        failure_monitor.started_ns = None

        if rclpy.ok():
            abort_motion(nav, manager)

        nav.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
