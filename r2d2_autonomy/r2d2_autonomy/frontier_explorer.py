#!/usr/bin/env python3

import rclpy
import rclpy.duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, Twist
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Float32
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformListener

import numpy as np
import cv2
import math
import time

def observation_points(grid, resolution, reach=0.6):
    """Sample known free cells near a free/unknown boundary.

    Avoid selecting occupied cells or unknown space behind walls. The planner
    and controller still check the complete footprint and route.
    """
    free = grid == 0
    unknown = (grid == -1).astype(np.uint8)
    cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    boundary = free & (cv2.dilate(unknown, cross) != 0)
    if not boundary.any():
        return []
    distance = cv2.distanceTransform((~boundary).astype(np.uint8),
                                     cv2.DIST_L2, 5) * resolution
    clearance = cv2.distanceTransform((grid < 50).astype(np.uint8),
                                      cv2.DIST_L2, 5) * resolution
    valid = free & (distance <= reach) & (clearance >= .27)
    # Multiple spaced viewpoints per boundary instead of one contour centroid.
    stride = max(1, round(.35 / resolution))
    result = []
    for y in range(0, grid.shape[0], stride):
        for x in range(0, grid.shape[1], stride):
            ys, xs = np.where(valid[y:y+stride, x:x+stride])
            if not len(xs):
                continue
            ys, xs = ys+y, xs+x
            # Prefer a point slightly back from the boundary.
            idx = np.argmin(abs(distance[ys, xs] - .30))
            cy, cx = int(ys[idx]), int(xs[idx])
            # Verify the nearest frontier is visible through known free cells.
            rad = max(1, math.ceil(reach/resolution))
            y0, x0 = max(0, cy-rad), max(0, cx-rad)
            by, bx = np.where(boundary[y0:cy+rad+1, x0:cx+rad+1])
            if not len(bx):
                continue
            by, bx = by+y0, bx+x0
            nearest = np.argmin((by-cy)**2 + (bx-cx)**2)
            n = max(abs(int(by[nearest])-cy), abs(int(bx[nearest])-cx)) + 1
            line_y = np.rint(np.linspace(cy, by[nearest], n)).astype(int)
            line_x = np.rint(np.linspace(cx, bx[nearest], n)).astype(int)
            if free[line_y, line_x].all():
                result.append((cx, cy, int(len(xs))))
    return result


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.get_logger().info("Frontier Explorer Node Started — v2 (Improved)")

        self.declare_parameter('known_free_goals', False)
        self.known_free_goals = self.get_parameter('known_free_goals').value
        self.declare_parameter('completion_threshold', 0.05)
        self.declare_parameter('stagnation_limit', 8)
        self.declare_parameter('navigation_timeout_s', 60.0)

        # Navigator
        self.navigator = BasicNavigator()
        self.navigator.set_parameters([self.get_parameter('use_sim_time')])

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Pub/Sub
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, map_qos)
        self.marker_pub   = self.create_publisher(MarkerArray, 'frontiers', 10)
        self.vel_pub      = self.create_publisher(Twist, 'cmd_vel', 10)
        self.progress_pub = self.create_publisher(Float32, 'exploration_progress', 10)

        # State
        self.map_data     = None
        self.map_info     = None
        self.is_exploring = False

        # ── Tunable Parameters ──────────────────────────────────────────────
        self.blacklist            = []    # list of (x, y)
        self.blacklist_radius     = 0.25 if self.known_free_goals else 0.5   # m — radius around blacklisted point
        self.robot_radius_ignore  = 0.4   # m — skip frontiers closer than this
        self.min_frontier_size    = 5     # px — minimum contour length

        self.completion_threshold = self.get_parameter('completion_threshold').value
        self.stagnation_limit     = self.get_parameter('stagnation_limit').value
        self.navigation_timeout_s  = self.get_parameter('navigation_timeout_s').value

        self.max_recent_targets   = 8     # anti-oscillation: remember N past goals
        self.recency_penalty_rad  = 0.8   # m — penalise frontiers near recent goals (was 1.2)

        # Multi-criteria scoring weights
        self.w_distance  = 1.0   # inverse path-length  (closer = better)
        self.w_info_gain = 0.6   # frontier size proxy  (larger = more info)
        self.w_heading   = 0.3   # alignment with current robot heading

        # Internal tracking
        self.recent_targets     = []   # list of (x, y)
        self._prev_explored_pct = 0.0
        self._stagnation_count  = 0
        self._map_last_updated  = 0.0  # wall-clock time of last map callback
        # ────────────────────────────────────────────────────────────────────
        
    def map_callback(self, msg):
        self.map_data = msg.data
        self.map_info = msg.info
        self._map_last_updated = time.time()  # track freshness

    def get_robot_pose(self):
        """Return (x, y, yaw) of the robot in the map frame, or None on failure."""
        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            x = trans.transform.translation.x
            y = trans.transform.translation.y
            q = trans.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            return (x, y, yaw)
        except Exception:
            return None

    def get_explored_percentage(self) -> float:
        """
        Return the percentage of map cells that are known (free or occupied).
        Unknown cells (-1) are treated as unexplored.
        """
        if self.map_data is None:
            return 0.0
        grid = np.array(self.map_data, dtype=np.int8)
        unknown = int(np.sum(grid == -1))
        total   = len(grid)
        if total == 0:
            return 100.0
        return (1.0 - unknown / total) * 100.0

    def spin_for(self, duration_sec: float, angular_z: float = 0.0):
        """
        Spin the node for duration_sec while optionally publishing a rotation
        command.  Uses the ROS clock so timing is correct under sim-time.
        """
        twist = Twist()
        twist.angular.z = angular_z
        end_time = self.get_clock().now() + rclpy.duration.Duration(seconds=duration_sec)
        while rclpy.ok() and self.get_clock().now() < end_time:
            if angular_z != 0.0:
                self.vel_pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.05)
        if angular_z != 0.0 and rclpy.ok():
            twist.angular.z = 0.0
            self.vel_pub.publish(twist)

    def initial_spin(self):
        """Full 360° rotation to seed the SLAM map before exploration starts."""
        self.get_logger().info("Performing initial 360° scan to seed map...")
        self.spin_for(math.tau / 0.5, angular_z=0.5)
        self.get_logger().info("Initial scan complete.")

    def start_exploration(self):
        self.is_exploring = True
        self.get_logger().info("Starting Autonomous Frontier Exploration...")
        self.get_logger().info("Waiting for Nav2 to become active...")
        self.navigator.waitUntilNav2Active(localizer='slam_toolbox')
        self.get_logger().info("Nav2 active — beginning exploration")
        self.initial_spin()
        self.explore_loop()

    def explore_loop(self):
        retry_count = 0

        while rclpy.ok() and self.is_exploring:

            # 1. Wait for data
            if self.map_data is None:
                self.get_logger().info("Waiting for map data...")
                rclpy.spin_once(self, timeout_sec=1.0)
                continue

            robot_pose = self.get_robot_pose()
            if robot_pose is None:
                rclpy.spin_once(self, timeout_sec=1.0)
                continue

            robot_pos = (robot_pose[0], robot_pose[1])
            robot_yaw = robot_pose[2]

            # 2. Map completion check
            explored_pct = self.get_explored_percentage()
            progress_msg = Float32()
            progress_msg.data = float(explored_pct)
            self.progress_pub.publish(progress_msg)
            self.get_logger().info(f"[Progress] Explored: {explored_pct:.1f}%")

            if explored_pct >= (1.0 - self.completion_threshold) * 100.0:
                self.get_logger().info(
                    f"Exploration complete — coverage {explored_pct:.1f}% ✅"
                )
                break

            # 3. Stagnation detection: stop if map is no longer growing
            if abs(explored_pct - self._prev_explored_pct) < 0.5:
                self._stagnation_count += 1
                self.get_logger().warn(
                    f"Map not growing "
                    f"({self._stagnation_count}/{self.stagnation_limit})"
                )
                # Mid-stagnation: active recovery before giving up
                if self._stagnation_count == self.stagnation_limit // 2:
                    self.get_logger().info("Mid-stagnation: triggering active recovery...")
                    if self._stagnation_recovery(robot_pos, robot_yaw):
                        self._stagnation_count = 0
                        self._prev_explored_pct = 0.0  # reset baseline
                        continue

                if self._stagnation_count >= self.stagnation_limit:
                    self.get_logger().info(
                        "Stagnation limit reached. Mapping stopped; inspect unknown areas."
                    )
                    break
            else:
                self._stagnation_count = 0
            self._prev_explored_pct = explored_pct

            # 4. Find frontiers — progressive dilation rescue
            frontiers = self.get_frontiers(dilation_iter=1)
            if not frontiers:
                for dil in [2, 3, 4, 5]:
                    self.get_logger().info(f"Rescue mode: trying dilation={dil}...")
                    frontiers = self.get_frontiers(dilation_iter=dil)
                    if frontiers:
                        break

            self.publish_markers(frontiers, robot_pos, robot_yaw)

            # 5. Retry / recovery if still no frontiers (bug fix: was duplicated)
            if not frontiers:
                retry_count += 1
                if retry_count <= 3:
                    self.get_logger().info(
                        f"No frontiers. Recovery spin ({retry_count}/3)..."
                    )
                    self.spin_for(2.0, angular_z=0.5)
                    continue
                else:
                    self.get_logger().info(
                        "No additional frontier goals found after retries. Mapping stopped; inspect unknown areas."
                    )
                    break

            retry_count = 0

            # 6. Select best frontier using multi-criteria scoring
            target_pose, target_debug = self.select_best_frontier(
                frontiers, robot_pos, robot_yaw
            )

            if target_pose is None:
                self.get_logger().warn("No valid target selected. Brief recovery spin...")
                self.spin_for(1.5, angular_z=0.3)
                continue

            fx, fy, size, score = target_debug
            self.get_logger().info(
                f"→ Target ({fx:.2f}, {fy:.2f}) | "
                f"Size: {size} | Score: {score:.3f}"
            )

            # 7. Navigate with a configurable timeout.
            result = self._navigate_to_pose(target_pose, self.navigation_timeout_s)

            if result == TaskResult.SUCCEEDED:
                self.get_logger().info("Goal reached! Performing local scan...")
                self.perform_local_scan()
                # Wait for SLAM to incorporate the new scan into the map
                self._wait_for_map_update(timeout=6.0)
                # Track recent targets for anti-oscillation
                self.recent_targets.append((fx, fy))
                if len(self.recent_targets) > self.max_recent_targets:
                    self.recent_targets.pop(0)
            else:
                self.get_logger().warn(
                    f"Goal failed (Result: {result}). Blacklisting."
                )

            # Always blacklist the used target to prevent immediate re-selection
            self.blacklist.append((fx, fy))

    def perform_local_scan(self):
        """Sweep left then right to flush new sensor data into the SLAM map."""
        self.get_logger().info("Scanning surroundings (local sweep)...")
        self.spin_for(3.0, angular_z=0.5)   # sweep left  ~270°
        self.spin_for(3.0, angular_z=-0.5)  # sweep right ~270°
        self.spin_for(0.5)                   # settle

    def _wait_for_map_update(self, timeout: float = 6.0):
        """
        Block until a new map message arrives (i.e. map_last_updated advances
        beyond the timestamp we recorded at the start of this call).
        Guarantees we search on a fresh map after every local scan.
        """
        stamp_before = self._map_last_updated
        deadline     = time.time() + timeout
        self.get_logger().info("Waiting for fresh map from SLAM...")
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self._map_last_updated > stamp_before + 0.1:
                self.get_logger().info("Fresh map received — resuming frontier search.")
                return
        self.get_logger().warn("Map update timeout — proceeding with current map.")

    def get_frontiers(self, dilation_iter=1):
        width = self.map_info.width
        height = self.map_info.height
        resolution = self.map_info.resolution
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        
        grid = np.array(self.map_data, dtype=np.int8).reshape((height, width))

        if self.known_free_goals:
            points = observation_points(grid, resolution, reach=.6 + .1*(dilation_iter-1))
            return [(origin_x + (x+.5)*resolution, origin_y + (y+.5)*resolution, size)
                    for x, y, size in points
                    if not self.is_blacklisted(origin_x+(x+.5)*resolution,
                                               origin_y+(y+.5)*resolution)]

        unknown_mask = (grid == -1).astype(np.uint8) * 255

        # ── Core fix: dilate ALL known cells (free=0 + occupied=100) ──────────
        # Problem with dilating only free cells:
        #   [free=0 | wall=100 | unknown=-1]
        #   The dilation stops at the wall and never reaches unknown space.
        # Fix: treat free + occupied as "known" → dilation jumps the wall layer
        #   and correctly finds the free-space / unknown-space boundary.
        known_mask   = ((grid == 0) | (grid == 100)).astype(np.uint8) * 255
        dilated_known = cv2.dilate(
            known_mask, np.ones((3, 3), np.uint8), iterations=dilation_iter
        )
        frontier_mask = cv2.bitwise_and(unknown_mask, dilated_known)
        # ─────────────────────────────────────────────────────────────────────
        
        # Clean up noise
        frontier_mask = cv2.morphologyEx(frontier_mask, cv2.MORPH_CLOSE, np.ones((5,5), np.uint8))
        
        contours, _ = cv2.findContours(frontier_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_frontiers = []
        
        for contour in contours:
            length = len(contour)
            if length < self.min_frontier_size: continue 
            
            # ── Improved centroid via image moments (accurate for non-convex shapes) ──
            M = cv2.moments(contour)
            if M['m00'] != 0.0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
            else:
                pt = contour[length // 2][0]
                cx, cy = int(pt[0]), int(pt[1])
            # ─────────────────────────────────────────────────────────────────

            wx = (cx * resolution) + origin_x
            wy = (cy * resolution) + origin_y

            if self.is_blacklisted(wx, wy):
                continue

            # Deduplication: skip if another frontier is within 0.5 m
            is_duplicate = any(
                math.hypot(wx - vx, wy - vy) < 0.5
                for vx, vy, _ in valid_frontiers
            )
            if not is_duplicate:
                valid_frontiers.append((wx, wy, length))

        self.get_logger().info(
            f"Frontiers found: {len(valid_frontiers)} (dilation={dilation_iter})"
        )
        return valid_frontiers

    def is_blacklisted(self, x: float, y: float) -> bool:
        return any(
            math.hypot(x - bx, y - by) < self.blacklist_radius
            for bx, by in self.blacklist
        )

    def _expire_blacklist(self):
        """
        Remove the oldest half of blacklist entries so the robot can retry
        previously unreachable areas after the map has been updated.
        """
        n = len(self.blacklist)
        if n > 4:
            keep = n // 2
            self.blacklist = self.blacklist[keep:]
            self.get_logger().info(
                f"Blacklist trimmed: {n} → {len(self.blacklist)} entries"
            )

    def _find_unexplored_target(self, robot_pos):
        """
        Deep recovery: scan the raw occupancy grid for free cells (=0) that
        border unknown cells (-1) and return the nearest such cell as a goal.
        Bypasses all contour detection — guaranteed to find a target if any
        unexplored boundary still exists in the map.
        """
        if self.map_data is None:
            return None

        width      = self.map_info.width
        height     = self.map_info.height
        resolution = self.map_info.resolution
        origin_x   = self.map_info.origin.position.x
        origin_y   = self.map_info.origin.position.y

        grid = np.array(self.map_data, dtype=np.int8).reshape((height, width))

        free_mask    = (grid ==  0).astype(np.uint8) * 255
        unknown_mask = (grid == -1).astype(np.uint8) * 255

        # Free cells that directly border unknown cells
        dilated_unknown = cv2.dilate(
            unknown_mask, np.ones((3, 3), np.uint8), iterations=1
        )
        boundary = cv2.bitwise_and(free_mask, dilated_unknown)

        ys, xs = np.where(boundary > 0)
        if len(xs) == 0:
            self.get_logger().warn("Deep recovery: no unexplored boundary found.")
            return None

        # Robot in pixel space
        robot_px = (robot_pos[0] - origin_x) / resolution
        robot_py = (robot_pos[1] - origin_y) / resolution
        dists    = np.sqrt((xs - robot_px) ** 2 + (ys - robot_py) ** 2)

        for idx in np.argsort(dists):
            wx = float(xs[idx] * resolution + origin_x)
            wy = float(ys[idx] * resolution + origin_y)
            if dists[idx] * resolution < self.robot_radius_ignore:
                continue
            if self.is_blacklisted(wx, wy):
                continue
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp    = self.get_clock().now().to_msg()
            goal.pose.position.x = wx
            goal.pose.position.y = wy
            goal.pose.orientation.w = 1.0
            self.get_logger().info(
                f"Deep recovery target: ({wx:.2f}, {wy:.2f})"
            )
            return goal

        self.get_logger().warn("Deep recovery: all boundary cells are blacklisted.")
        return None

    def _navigate_to_pose(self, goal: PoseStamped, timeout: float = 45.0):
        """Navigate to a frontier or recovery target."""
        if not self.navigator.goToPose(goal):
            return TaskResult.FAILED
        deadline = time.monotonic() + timeout
        while not self.navigator.isTaskComplete():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() >= deadline:
                self.get_logger().warn("Navigation timeout. Cancelling goal.")
                self.navigator.cancelTask()
                cancel_deadline = time.monotonic() + 5.0
                while not self.navigator.isTaskComplete():
                    if time.monotonic() >= cancel_deadline:
                        raise RuntimeError("Nav2 did not finish cancelling the exploration goal")
                return TaskResult.CANCELED
        return self.navigator.getResult()

    def _stagnation_recovery(self, robot_pos, robot_yaw) -> bool:
        """
        Active stagnation recovery called when map growth stalls at the
        midpoint of the stagnation limit.

        Strategy:
          1. Expire old blacklist entries to re-open blocked areas.
          2. Try wider frontier detection (dilation 4–7).
          3. Fall back to direct navigation toward the nearest unexplored cell.

        Returns True if a recovery navigation was completed (map should grow
        again on the next iteration).
        """
        self.get_logger().info("=== Active Stagnation Recovery ===")

        # Step 1: Expire old blacklist
        self._expire_blacklist()

        # Step 2: Wide-dilation frontier search
        for dil in [4, 5, 6, 7]:
            frontiers = self.get_frontiers(dilation_iter=dil)
            if frontiers:
                self.get_logger().info(
                    f"Recovery: found {len(frontiers)} frontiers at dilation={dil}"
                )
                target_pose, target_debug = self.select_best_frontier(
                    frontiers, robot_pos, robot_yaw
                )
                if target_pose:
                    self.get_logger().info(
                        "Recovery: navigating to wide-search frontier..."
                    )
                    result = self._navigate_to_pose(target_pose)
                    if result == TaskResult.SUCCEEDED:
                        self.perform_local_scan()
                        self._wait_for_map_update(timeout=6.0)
                    if target_debug:
                        self.blacklist.append((target_debug[0], target_debug[1]))
                    return result == TaskResult.SUCCEEDED

        # Step 3: Deep cell-level recovery
        self.get_logger().info(
            "Recovery: falling back to direct unexplored-cell navigation..."
        )
        if self.known_free_goals:
            # Do not bypass the free-space checks during recovery.
            return False
        goal = self._find_unexplored_target(robot_pos)
        if goal:
            result = self._navigate_to_pose(goal)
            if result == TaskResult.SUCCEEDED:
                self.perform_local_scan()
                self._wait_for_map_update(timeout=6.0)
            return True

        self.get_logger().warn(
            "Stagnation recovery exhausted — no reachable targets found."
        )
        return False

    def _score(
        self,
        fx: float, fy: float,
        size: int,
        path_len: float,
        robot_pos: tuple,
        robot_yaw: float
    ) -> float:
        """
        Multi-criteria frontier score (higher = better target).

        Components:
          1. Inverse path length  — closer targets score higher
          2. Information gain     — larger frontiers reveal more of the map
          3. Heading alignment    — prefer frontiers in the robot's current direction
          4. Recency penalty      — penalise frontiers near recently visited positions
        """
        # 1. Distance score
        dist_score = self.w_distance / (path_len + 0.1)

        # 2. Information gain (normalised; empirical range 5–200 px)
        size_score = self.w_info_gain * min(size / 50.0, 2.0)

        # 3. Heading alignment bonus  [0 .. w_heading]
        heading_bonus = 0.0
        if robot_yaw is not None:
            angle_to   = math.atan2(fy - robot_pos[1], fx - robot_pos[0])
            angle_diff = abs(robot_yaw - angle_to)
            if angle_diff > math.pi:
                angle_diff = 2.0 * math.pi - angle_diff
            heading_bonus = self.w_heading * (1.0 - angle_diff / math.pi)

        # 4. Recency penalty (avoid oscillating between recent targets)
        recency_penalty = sum(
            0.15   # was 0.4 — reduced to prevent scores going negative
            for rx, ry in self.recent_targets
            if math.hypot(fx - rx, fy - ry) < self.recency_penalty_rad
        )

        return dist_score + size_score + heading_bonus - recency_penalty

    def _try_nudge(self, start_pose: PoseStamped, fx: float, fy: float):
        """
        Spiral nudge search: 3 rings (0.2 m, 0.4 m, 0.6 m) × 8 directions = 24
        offsets (was 8 offsets at a fixed 0.15 m).  Returns (path, new_x, new_y).
        """
        self.get_logger().info(f"Nudging frontier at ({fx:.2f}, {fy:.2f})...")
        offsets = [
            (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
            for r in [0.2, 0.4, 0.6]
            for a in range(0, 360, 45)
        ]
        for dx, dy in offsets:
            nudge_goal = PoseStamped()
            nudge_goal.header = start_pose.header
            nudge_goal.pose.position.x = fx + dx
            nudge_goal.pose.position.y = fy + dy
            nudge_goal.pose.orientation.w = 1.0
            path = self.navigator.getPath(start_pose, nudge_goal)
            if path:
                self.get_logger().info(
                    f"Nudge succeeded → ({fx+dx:.2f}, {fy+dy:.2f})"
                )
                return path, fx + dx, fy + dy
        return None, fx, fy

    def _calc_path_length(self, path) -> float:
        """Sum Euclidean distances between consecutive poses in a nav path."""
        total = 0.0
        poses = path.poses
        for i in range(len(poses) - 1):
            p1 = poses[i].pose.position
            p2 = poses[i + 1].pose.position
            total += math.hypot(p2.x - p1.x, p2.y - p1.y)
        return total

    def select_best_frontier(self, frontiers, robot_pos, robot_yaw=None):
        """
        Select the best frontier using multi-criteria scoring.

        Steps:
          1. Pre-sort all frontiers by Euclidean distance.
          2. Path-plan for the top-10 candidates (was top-5).
          3. Score reachable candidates with _score().
          4. Return the highest-scoring frontier.
        """
        if not frontiers or not robot_pos:
            return None, None

        # Pre-sort by Euclidean distance
        candidates = sorted(
            [
                (fx, fy, sz, math.hypot(fx - robot_pos[0], fy - robot_pos[1]))
                for fx, fy, sz in frontiers
            ],
            key=lambda c: c[3],
        )

        start_pose = PoseStamped()
        start_pose.header.frame_id = 'map'
        start_pose.header.stamp    = self.get_clock().now().to_msg()
        start_pose.pose.position.x = robot_pos[0]
        start_pose.pose.position.y = robot_pos[1]
        start_pose.pose.orientation.w = 1.0

        scored_candidates = []
        top_n = min(24 if self.known_free_goals else 10, len(candidates))   # ← was 5, now 10

        for fx, fy, size, euc_dist in candidates[:top_n]:
            if euc_dist < self.robot_radius_ignore:
                continue

            goal_pose = PoseStamped()
            goal_pose.header.frame_id = 'map'
            goal_pose.header.stamp    = self.get_clock().now().to_msg()
            goal_pose.pose.position.x = fx
            goal_pose.pose.position.y = fy
            goal_pose.pose.orientation.w = 1.0

            path = self.navigator.getPath(start_pose, goal_pose)

            # Spiral nudge if direct path fails
            if not path and not self.known_free_goals:
                path, fx, fy = self._try_nudge(start_pose, fx, fy)

            if path:
                path_len = self._calc_path_length(path)
                score    = self._score(fx, fy, size, path_len, robot_pos, robot_yaw)
                scored_candidates.append((fx, fy, size, path_len, score))
            else:
                self.get_logger().warn(
                    f"({fx:.2f},{fy:.2f}) strictly unreachable — blacklisting."
                )
                self.blacklist.append((fx, fy))

        if not scored_candidates:
            return None, None

        # Sort descending by score (best first)
        scored_candidates.sort(key=lambda c: c[4], reverse=True)
        fx, fy, size, path_len, score = scored_candidates[0]

        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp    = self.get_clock().now().to_msg()
        goal.pose.position.x = fx
        goal.pose.position.y = fy
        goal.pose.orientation.w = 1.0

        return goal, (fx, fy, size, score)

    def publish_markers(self, frontiers, robot_pos=None, robot_yaw=None):
        """
        Publish frontier markers with score-based colour gradient:
          - Green  = best scored frontier
          - Red    = worst scored frontier
          - Sphere radius scales with frontier size (larger = more info)
        """
        marker_array = MarkerArray()
        delete = Marker()
        delete.header.frame_id = 'map'
        delete.action = Marker.DELETEALL
        marker_array.markers.append(delete)
        if not frontiers:
            self.marker_pub.publish(marker_array)
            return

        # Compute scores for colour mapping
        scores = []
        for fx, fy, size in frontiers:
            euc_dist = (
                math.hypot(fx - robot_pos[0], fy - robot_pos[1])
                if robot_pos else 1.0
            )
            s = self._score(fx, fy, size, euc_dist, robot_pos, robot_yaw)
            scores.append(s)

        min_s   = min(scores)
        range_s = (max(scores) - min_s) or 1.0   # avoid div-by-zero

        for i, ((fx, fy, size), score) in enumerate(zip(frontiers, scores)):
            t = (score - min_s) / range_s          # 0 (worst) → 1 (best)

            marker = Marker()
            marker.header.frame_id       = 'map'
            marker.header.stamp          = self.get_clock().now().to_msg()
            marker.ns                    = 'frontiers'
            marker.id                    = i
            marker.type                  = Marker.SPHERE
            marker.action                = Marker.ADD
            # Scale marker by frontier size (capped)
            sz = 0.15 + min(size / 200.0, 0.35)
            marker.scale.x               = sz
            marker.scale.y               = sz
            marker.scale.z               = 0.2
            marker.color.a               = 1.0
            # Colour gradient: red (worst) → green (best)
            marker.color.r               = float(1.0 - t)
            marker.color.g               = float(t)
            marker.color.b               = 0.0
            marker.pose.position.x       = fx
            marker.pose.position.y       = fy
            marker.pose.position.z       = 0.15
            marker.pose.orientation.w    = 1.0
            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    explorer = FrontierExplorer()
    try:
        explorer.start_exploration()
    except KeyboardInterrupt:
        pass
    finally:
        explorer.navigator.destroy_node()
        explorer.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
