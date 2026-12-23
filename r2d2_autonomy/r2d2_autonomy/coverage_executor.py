#!/usr/bin/env python3
"""
coverage_executor.py
────────────────────
ROS 2 node that:
  1. Waits for Nav2 and AMCL's map transform
  2. Segments the saved map into rooms (RoomSegmenter)
  3. Plans a boustrophedon path for each room (BoustrophedonPlanner)
  4. Plans and follows each leg with Nav2
  5. Publishes:
       /coverage_path      — nav_msgs/Path          (full planned path)
       /cleaning_progress  — std_msgs/Float32        (% complete 0-100)
       /room_markers       — visualization_msgs/MarkerArray  (room labels)
"""

import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from geometry_msgs.msg import Point, PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray

from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from ament_index_python.packages import get_package_share_directory

from r2d2_autonomy.room_segmenter import RoomSegmenter
from r2d2_autonomy.path_planner   import BoustrophedonPlanner, Waypoint


def _yaw_to_quaternion(yaw: float):
    """Return (qx, qy, qz, qw) for a pure yaw rotation."""
    from geometry_msgs.msg import Quaternion
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def _make_pose_stamped(x: float, y: float, yaw: float,
                       frame: str = 'map') -> PoseStamped:
    ps = PoseStamped()
    ps.header.frame_id = frame
    ps.pose.position.x = x
    ps.pose.position.y = y
    ps.pose.position.z = 0.0
    ps.pose.orientation = _yaw_to_quaternion(yaw)
    return ps


class LocalizationJump(RuntimeError):
    """AMCL substantially changed its map-to-odom correction."""


class WaypointStalled(RuntimeError):
    """Nav2 aborted the leg after its progress checker detected a stall."""


def _localization_change(previous, current, robot_in_odom):
    """Compare both map corrections at the same physical point on the robot."""
    x, y = robot_in_odom.x, robot_in_odom.y
    old_x, old_y, old_yaw = previous
    new_x, new_y, new_yaw = current
    delta_cos = math.cos(new_yaw) - math.cos(old_yaw)
    delta_sin = math.sin(new_yaw) - math.sin(old_yaw)
    dx = new_x - old_x + delta_cos * x - delta_sin * y
    dy = new_y - old_y + delta_sin * x + delta_cos * y
    return math.hypot(dx, dy), abs(math.remainder(new_yaw - old_yaw, math.tau))


class CoverageExecutor(Node):
    def __init__(self):
        super().__init__('coverage_executor')
        self.get_logger().info('Coverage Executor — starting up')

        # ── Parameters ────────────────────────────────────────────────────
        self.declare_parameter('coverage_width_m',  0.35)
        self.declare_parameter('robot_radius_m',    0.25)
        self.declare_parameter('doorway_width_m',   0.70)
        self.declare_parameter('initial_pose_x',    2.5)
        self.declare_parameter('initial_pose_y',    1.5)
        self.declare_parameter('initial_pose_yaw',  0.0)
        self.declare_parameter('waypoint_timeout_s', 30.0)
        self.declare_parameter('skip_on_failure',    True)

        self.coverage_width_m   = self.get_parameter('coverage_width_m').value
        self.robot_radius_m     = self.get_parameter('robot_radius_m').value
        self.doorway_width_m    = self.get_parameter('doorway_width_m').value
        self.init_x             = self.get_parameter('initial_pose_x').value
        self.init_y             = self.get_parameter('initial_pose_y').value
        self.init_yaw           = self.get_parameter('initial_pose_yaw').value
        self.waypoint_timeout_s = self.get_parameter('waypoint_timeout_s').value
        self.skip_on_failure    = self.get_parameter('skip_on_failure').value

        # ── Map paths ─────────────────────────────────────────────────────
        pkg_nav = get_package_share_directory('r2d2_navigation')
        default_map = os.path.join(pkg_nav, 'maps', 'my_map.yaml')
        self.map_yaml = self.declare_parameter('map', default_map).value

        # ── Publishers ────────────────────────────────────────────────────
        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.path_pub     = self.create_publisher(Path,        '/coverage_path',     transient_qos)
        self.progress_pub = self.create_publisher(Float32,     '/cleaning_progress', transient_qos)
        self.marker_pub   = self.create_publisher(MarkerArray, '/room_markers',      transient_qos)
        self.coverage_lines_pub = self.create_publisher(
            MarkerArray, '/coverage_lines', transient_qos)

        self.square_room_straight_paths = self.declare_parameter(
            'square_room_straight_paths', False).value
        if self.square_room_straight_paths:
            self.square_plan_pub = self.create_publisher(Path, '/plan', 10)

        self.navigator = BasicNavigator()
        self.navigator.set_parameters([self.get_parameter('use_sim_time')])

        # Keep TF and its clock current even while BasicNavigator waits on actions.
        self.tf_node = Node(
            'coverage_tf_listener', use_global_arguments=False,
            parameter_overrides=[Parameter(
                'use_sim_time', value=self.get_parameter('use_sim_time').value)])
        self.tf_buffer = Buffer(node=self.tf_node)
        self.tf_listener = TransformListener(self.tf_buffer, self.tf_node, spin_thread=True)
        self.last_map_correction = None
        self.last_transform_seen = time.monotonic()

    def run(self):
        for name in ('amcl', 'planner_server', 'controller_server', 'collision_monitor'):
            self._wait_for_active_node(name)
        self.last_transform_seen = time.monotonic()
        while self.last_map_correction is None:
            self._check_localization()
        if self.square_room_straight_paths:
            self.get_logger().info('Waiting for map-to-base_footprint TF to be ready')
            if not self._wait_for_robot_pose():
                return
        self._run_coverage()

    def _wait_for_active_node(self, name):
        self.get_logger().info(f'Waiting for {name} to become active')
        client = self.create_client(GetState, f'{name}/get_state')
        deadline = time.monotonic() + 30.0
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                if not client.wait_for_service(timeout_sec=0.5):
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
                if not future.done():
                    client.remove_pending_request(future)
                elif future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    return
                time.sleep(0.2)
            raise RuntimeError(f'{name} did not become active within 30 seconds. Check its launch logs.')
        finally:
            self.destroy_client(client)

    def _check_localization(self):
        rclpy.spin_once(self, timeout_sec=0.05)
        try:
            transform = self.tf_buffer.lookup_transform('map', 'odom', Time()).transform
            robot_in_odom = self.tf_buffer.lookup_transform(
                'odom', 'base_footprint', Time()).transform.translation
        except TransformException as exc:
            if time.monotonic() - self.last_transform_seen > 5.0:
                raise RuntimeError('Map-to-robot TF chain is unavailable') from exc
            return

        self.last_transform_seen = time.monotonic()
        position = transform.translation
        q = transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        previous = self.last_map_correction
        self.last_map_correction = (position.x, position.y, yaw)
        if previous is not None:
            distance, angle = _localization_change(
                previous, self.last_map_correction, robot_in_odom)
            if distance > 0.5 or angle > math.radians(35):
                raise LocalizationJump(
                    f'AMCL shifted the robot pose ({distance:.2f} m, '
                    f'{math.degrees(angle):.0f} deg)')
        return robot_in_odom

    def _run_coverage(self):
        # ── 1. Segment rooms ──────────────────────────────────────────────
        segmenter = RoomSegmenter(
            pgm_path        = None,
            yaml_path       = self.map_yaml,
            doorway_width_m = self.doorway_width_m,
        )
        segmenter.load()
        rooms = segmenter.segment()
        self.get_logger().info(f'Found {len(rooms)} rooms')

        if not rooms:
            self.get_logger().warn('No rooms found — is the map saved?')
            return

        # ── 2. Plan paths ─────────────────────────────────────────────────
        planner = BoustrophedonPlanner(
            coverage_width_m = self.coverage_width_m,
            robot_radius_m   = self.robot_radius_m,
        )
        ordered = planner.plan_all_rooms(
            rooms, segmenter,
            robot_pos=(self.init_x, self.init_y)
        )

        if not ordered:
            self.get_logger().warn('No waypoints generated — rooms too small?')
            return

        # ── 3. Collect all waypoints & publish path + room markers ─────────
        all_waypoints: list[Waypoint] = []
        for _, wps in ordered:
            all_waypoints.extend(wps)

        self._publish_path(all_waypoints)
        self._publish_room_markers(ordered, segmenter)

        total = len(all_waypoints)
        self.get_logger().info(
            f'Total waypoints: {total} across {len(ordered)} room(s)')

        self._publish_progress(0.0)
        completed = 0
        unreachable = 0
        for room, waypoints in ordered:
            self.get_logger().info(f'Cleaning room {room.label} ({len(waypoints)} waypoints)')
            for index, waypoint in enumerate(waypoints, start=1):
                reached = self._visit_waypoint(waypoint, index)
                if reached is None:
                    unreachable += 1
                    self.get_logger().warning(
                        f'Room {room.label}, waypoint {index} unreachable '
                        f'at ({waypoint.x:.2f}, {waypoint.y:.2f}); skipping without moving')
                    continue
                if reached:
                    completed += 1
                    self._publish_progress(100.0 * completed / total)
                else:
                    self.get_logger().warning(f'Room {room.label}, waypoint {index} failed')
                    if not self.skip_on_failure:
                        return

        message = f'Visited {completed}/{total} cleaning waypoints; {unreachable} had no Nav2 path'
        if completed == total:
            self.get_logger().info(message)
        else:
            self.get_logger().warning(message)

    def _visit_waypoint(self, waypoint, index):
        # Retry recoverable failures only in the empty square-room demo.
        max_attempts = 3 if self.square_room_straight_paths else 1
        for attempt in range(1, max_attempts + 1):
            try:
                return self._execute_waypoint(waypoint, index)
            except (LocalizationJump, WaypointStalled) as exc:
                if attempt == max_attempts:
                    if isinstance(exc, WaypointStalled):
                        self.get_logger().warning(str(exc))
                        return False
                    raise RuntimeError(
                        f'{exc}. Cleaning stopped at waypoint {index}. '
                        'Verify the saved map and initial pose.') from exc
                self.get_logger().warning(
                    f'{exc}. Waiting for localization before retrying waypoint {index} '
                    f'(attempt {attempt + 1}/{max_attempts}).')
                self._wait_for_stable_localization()
        return False

    def _execute_waypoint(self, waypoint, index):
        goal = _make_pose_stamped(waypoint.x, waypoint.y, waypoint.yaw)
        goal.header.stamp = self.navigator.get_clock().now().to_msg()
        self._check_localization()
        if self.square_room_straight_paths:
            pose = self._wait_for_robot_pose()
            if pose is None:
                return False
            start = pose.transform.translation
            goal.header.stamp = pose.header.stamp
            path = self._square_room_path(goal, start)
            if path is None:
                return True
            self.get_logger().info(
                f'Square-room leg {index}: start ({start.x:.2f}, {start.y:.2f}), '
                f'TF time {pose.header.stamp.sec}.{pose.header.stamp.nanosec:09d}, '
                f'{len(path.poses)} path poses')
        else:
            path = self.navigator.getPath(PoseStamped(), goal)
        if path is None or not path.poses:
            return None
        self._check_localization()
        if self.square_room_straight_paths:
            self.square_plan_pub.publish(path)
        self.get_logger().info(
            f'Following Nav2 path to waypoint {index} at ({waypoint.x:.2f}, {waypoint.y:.2f})')
        # A new ultrasonic obstacle can appear after this leg was planned.
        # FollowPath does not run Nav2's NavigateToPose replanning tree.
        # Request one fresh plan on failure, including for straight demo legs.
        stalled = None
        try:
            if self._follow_path(path):
                return True
        except WaypointStalled as exc:
            stalled = exc

        self._check_localization()
        goal.header.stamp = self.navigator.get_clock().now().to_msg()
        alternate = self.navigator.getPath(PoseStamped(), goal)
        if alternate is None or not alternate.poses:
            self.get_logger().warning(
                f'Waypoint {index}: no path on updated costmap after failed leg')
            if stalled is not None:
                raise stalled
            return None

        self._check_localization()
        if self.square_room_straight_paths:
            self.square_plan_pub.publish(alternate)
        self.get_logger().info(
            f'Waypoint {index}: following one replanned path from updated costmap')
        return self._follow_path(alternate)

    def _wait_for_stable_localization(self):
        deadline = time.monotonic() + 8.0
        stable_since = None
        anchor = None
        while rclpy.ok() and time.monotonic() < deadline:
            try:
                robot_in_odom = self._check_localization()
            except LocalizationJump:
                stable_since = None
                continue
            if robot_in_odom is None:
                stable_since = None
                continue
            current = self.last_map_correction
            now = time.monotonic()
            if stable_since is None:
                anchor, stable_since = current, now
                continue
            distance, angle = _localization_change(anchor, current, robot_in_odom)
            if distance > 0.10 or angle > math.radians(5):
                anchor, stable_since = current, now
            elif now - stable_since >= 1.0:
                # The next attempt also requires a newly stamped full TF chain.
                return
        raise RuntimeError('Localization did not settle after cancelling the cleaning path')

    def _wait_for_robot_pose(self):
        deadline = time.monotonic() + 10.0
        clock = self.tf_node.get_clock()
        requested = clock.now().nanoseconds
        detail = 'waiting for TF'
        while rclpy.ok():
            self._check_localization()
            try:
                pose = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            except TransformException as exc:
                detail = str(exc)
            else:
                stamp = Time.from_msg(pose.header.stamp).nanoseconds
                age = clock.now().nanoseconds - stamp
                if stamp > 0 and stamp >= requested and abs(age) <= 500_000_000:
                    return pose
                detail = (f'latest TF time {stamp / 1e9:.3f} s, '
                          f'requested after {requested / 1e9:.3f} s, age {age / 1e9:.3f} s')
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f'No fresh map-to-base_footprint transform after 10 seconds ({detail})')
        return None

    def _square_room_path(self, goal, start):
        # This mode is for the known, empty square-room world and map.
        end = goal.pose.position
        if max(abs(start.x), abs(start.y), abs(end.x), abs(end.y)) > 4.0:
            raise RuntimeError('Square-room path endpoint outside the tested clearance envelope')

        dx, dy = end.x - start.x, end.y - start.y
        distance = math.hypot(dx, dy)
        if distance <= 0.12:
            # The robot is already inside the position goal tolerance.
            return None

        yaw = math.atan2(dy, dx)
        path = Path()
        path.header = goal.header
        count = math.ceil(distance / 0.04)
        for index in range(count + 1):
            fraction = index / count
            pose = _make_pose_stamped(start.x + fraction * dx, start.y + fraction * dy, yaw)
            pose.header = goal.header
            path.poses.append(pose)
        return path

    def _follow_path(self, path):
        if not self.navigator.followPath(path):
            return False

        deadline = time.monotonic() + self.waypoint_timeout_s
        while not self.navigator.isTaskComplete():
            try:
                self._check_localization()
            except RuntimeError:
                self._cancel_goal()
                raise
            if time.monotonic() >= deadline:
                goal = path.poses[-1].pose.position
                details = f'path endpoint ({goal.x:.2f}, {goal.y:.2f})'
                try:
                    robot = self.tf_buffer.lookup_transform(
                        path.header.frame_id, 'base_footprint', Time()).transform.translation
                except TransformException as exc:
                    details += f', robot pose unavailable ({exc})'
                else:
                    remaining = math.hypot(goal.x - robot.x, goal.y - robot.y)
                    details += f', robot ({robot.x:.2f}, {robot.y:.2f}), {remaining:.2f} m away'
                self.get_logger().warning(
                    f'FollowPath timed out after {self.waypoint_timeout_s:.1f} s: {details}')
                self._cancel_goal()
                return False
        self._check_localization()
        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            return True
        if result == TaskResult.FAILED:
            action_result = self.navigator.result_future.result().result
            self.get_logger().warning(
                f'FollowPath failed ({action_result.error_code}): {action_result.error_msg}')
            if (self.square_room_straight_paths
                    and action_result.error_code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS):
                raise WaypointStalled('Nav2 failed to make progress')
        return False

    def _cancel_goal(self):
        self.navigator.cancelTask()
        deadline = time.monotonic() + 5.0
        while not self.navigator.isTaskComplete():
            if time.monotonic() >= deadline:
                raise RuntimeError('Nav2 did not finish cancelling the cleaning goal')

    # ──────────────────────────────────────────────────────────────────────
    def _publish_progress(self, pct: float):
        msg = Float32()
        msg.data = float(pct)
        self.progress_pub.publish(msg)

    def _publish_path(self, waypoints: list):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp    = self.get_clock().now().to_msg()
        for wp in waypoints:
            ps = _make_pose_stamped(wp.x, wp.y, wp.yaw)
            ps.header.stamp = path.header.stamp
            path.poses.append(ps)
        self.path_pub.publish(path)
        lines = MarkerArray()
        for name, rgb, height, width in (
            ('planned_sweeps', (0.10, 0.78, 0.26), 0.03, 0.055),
            ('planned_transfers', (1.0, 0.53, 0.08), 0.04, 0.065),
        ):
            marker = Marker()
            marker.header = path.header
            marker.ns = name
            marker.type = Marker.LINE_LIST
            marker.pose.orientation.w = 1.0
            marker.scale.x = width
            marker.color.r, marker.color.g, marker.color.b = rgb
            marker.color.a = 1.0
            is_sweep = name == 'planned_sweeps'
            for start, end in zip(waypoints, waypoints[1:]):
                if end.ends_sweep == is_sweep:
                    marker.points.extend([
                        Point(x=start.x, y=start.y, z=height),
                        Point(x=end.x, y=end.y, z=height),
                    ])
            lines.markers.append(marker)
        self.coverage_lines_pub.publish(lines)
        self.get_logger().info(f'Published /coverage_path ({len(waypoints)} poses)')

    def _publish_room_markers(self, ordered, segmenter):
        ma = MarkerArray()
        colors = [
            (0.2, 0.6, 1.0),   # blue
            (0.2, 1.0, 0.4),   # green
            (1.0, 0.8, 0.2),   # yellow
            (1.0, 0.4, 0.2),   # orange
            (0.8, 0.2, 1.0),   # purple
            (0.2, 1.0, 1.0),   # cyan
        ]
        for i, (room, _) in enumerate(ordered):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp    = self.get_clock().now().to_msg()
            m.ns   = 'rooms'
            m.id   = i
            m.type = Marker.TEXT_VIEW_FACING
            m.action = Marker.ADD
            m.pose.position.x = room.centroid_world[0]
            m.pose.position.y = room.centroid_world[1]
            m.pose.position.z = 0.3
            m.pose.orientation.w = 1.0
            m.scale.z = 0.4
            c = colors[i % len(colors)]
            m.color.r = c[0]
            m.color.g = c[1]
            m.color.b = c[2]
            m.color.a = 1.0
            m.text = f'Room {i + 1}'
            ma.markers.append(m)
        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = CoverageExecutor()
    try:
        node.run()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError, ValueError) as exc:
        node.get_logger().error(str(exc))
        raise SystemExit(1) from exc
    finally:
        node.navigator.destroy_node()
        node.tf_listener.executor.shutdown()
        node.tf_listener.dedicated_listener_thread.join()
        del node.tf_listener
        node.tf_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
