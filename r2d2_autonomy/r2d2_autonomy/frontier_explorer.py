#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, Point, Twist
from visualization_msgs.msg import Marker, MarkerArray
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformListener

import numpy as np
import cv2
import math
import time

class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.get_logger().info("Frontier Explorer Node Started (Robust Smart Version)")

        # Navigator
        self.navigator = BasicNavigator()
        
        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Pub/Sub
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'frontiers', 10)
        self.vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        self.map_data = None
        self.map_info = None
        self.is_exploring = False
        
        # Parameters
        self.blacklist = [] 
        self.blacklist_radius = 0.5 
        self.robot_radius_ignore = 0.4 # Ignore frontiers too close to robot (step 1)
        self.min_frontier_size = 5     # Small size to ensure we find targets (robustness)
        
    def map_callback(self, msg):
        self.map_data = msg.data
        self.map_info = msg.info

    def get_robot_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            return (trans.transform.translation.x, trans.transform.translation.y)
        except Exception:
            return None

    def initial_spin(self):
        self.get_logger().info("Performing Initial Spin to build map...")
        twist = Twist()
        twist.angular.z = 0.5 
        
        for _ in range(40): # Spin ~8 seconds
            self.vel_pub.publish(twist)
            time.sleep(0.2)
            rclpy.spin_once(self, timeout_sec=0.0)
            
        twist.angular.z = 0.0
        self.vel_pub.publish(twist)
        self.get_logger().info("Spin Complete.")

    def start_exploration(self):
        self.is_exploring = True
        self.get_logger().info("Starting Exploration...")
        self.initial_spin()
        self.explore_loop()

    def explore_loop(self):
        retry_count = 0
        
        while rclpy.ok() and self.is_exploring:
            # 1. Check data availability
            if self.map_data is None:
                self.get_logger().info("Waiting for map data...")
                rclpy.spin_once(self, timeout_sec=1.0)
                continue
            
            robot_pos = self.get_robot_pose()
            if robot_pos is None:
                rclpy.spin_once(self, timeout_sec=1.0)
                continue

            # 2. Find Frontiers
            frontiers = self.get_frontiers(dilation_iter=1)
            
            # 3. Retry Logic if empty (Rescue Mode)
            if not frontiers:
                self.get_logger().info("No standard frontiers found. Attempting wide-search (Rescue Mode)...")
                frontiers = self.get_frontiers(dilation_iter=3)
            
            self.publish_markers(frontiers)
            
            if not frontiers:
                if retry_count < 3:
                    self.get_logger().info(f"No frontiers found. Retrying... ({retry_count+1}/3)")
                    twist = Twist()
                    twist.angular.z = 0.5
                    self.vel_pub.publish(twist)
                    time.sleep(1.0)
            # 3. Retry Logic if empty
            if not frontiers:
                if retry_count < 3:
                    self.get_logger().info(f"No frontiers found. Retrying... ({retry_count+1}/3)")
                    twist = Twist()
                    twist.angular.z = 0.5
                    self.vel_pub.publish(twist)
                    time.sleep(1.0)
                    retry_count += 1
                    continue
                else:
                    self.get_logger().info("No reachable frontiers left. Exploration Complete! ✅")
                    break
            
            retry_count = 0 

            # 4. Select Best Target (Priority: Nearest Frontier)
            target_pose, target_debug = self.select_best_frontier(frontiers, robot_pos)

            if target_pose:
                self.get_logger().info(f"Navigating to Nearest Frontier: {target_pose.pose.position.x:.2f}, {target_pose.pose.position.y:.2f} (Size: {target_debug})")
                self.navigator.goToPose(target_pose)
                
                # Set a timeout for navigation (e.g., 60 seconds)
                start_time = self.get_clock().now()
                while not self.navigator.isTaskComplete():
                    rclpy.spin_once(self, timeout_sec=0.1)
                    if (self.get_clock().now() - start_time).nanoseconds > 30 * 1e9:
                        self.get_logger().warn("Navigation timed out! Aborting.")
                        self.navigator.cancelTask()
                        break
                
                result = self.navigator.getResult()
                
                if result == TaskResult.SUCCEEDED:
                    self.get_logger().info('Goal succeeded! Performing local scan to verify area...')
                    self.perform_local_scan() 
                    self.blacklist.append(target_debug[0:2]) 
                else: 
                    # FAILED, CANCELED, or ABORTED
                    self.get_logger().warn(f'Goal unreachable (Result: {result}). Blacklisting area.')
                    # Blacklist this point so we don't try it again
                    self.blacklist.append(target_debug[0:2])
            else:
                self.get_logger().info(f"No valid targets generated.")
                break

    def perform_local_scan(self):
        """Rotate left and right to update map with new sensor data."""
        self.get_logger().info("Scanning surroundings...")
        twist = Twist()
        
        # Rotate Left
        twist.angular.z = 0.5
        for _ in range(15): # ~3 sec
            self.vel_pub.publish(twist)
            time.sleep(0.1)
            rclpy.spin_once(self, timeout_sec=0.0)
            
        # Rotate Right (Sweep back)
        twist.angular.z = -0.5
        for _ in range(30): # ~6 sec
            self.vel_pub.publish(twist)
            time.sleep(0.1)
            rclpy.spin_once(self, timeout_sec=0.0)
            
        # Stop
        twist.angular.z = 0.0
        self.vel_pub.publish(twist)
        time.sleep(0.5)

    def get_frontiers(self, dilation_iter=1):
        width = self.map_info.width
        height = self.map_info.height
        resolution = self.map_info.resolution
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        
        grid = np.array(self.map_data, dtype=np.int8).reshape((height, width))
        
        unknown_mask = (grid == -1).astype(np.uint8) * 255
        free_mask = (grid == 0).astype(np.uint8) * 255
        
        # Standardize dilation
        dilated_free = cv2.dilate(free_mask, np.ones((3,3), np.uint8), iterations=dilation_iter)
        frontier_mask = cv2.bitwise_and(unknown_mask, dilated_free)
        
        # Clean up noise
        frontier_mask = cv2.morphologyEx(frontier_mask, cv2.MORPH_CLOSE, np.ones((5,5), np.uint8))
        
        contours, _ = cv2.findContours(frontier_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_frontiers = []
        
        for contour in contours:
            length = len(contour)
            if length < self.min_frontier_size: continue 
            
            # Point on Edge (Middle of contour)
            mid_idx = length // 2
            pt = contour[mid_idx][0]
            wx = (pt[0] * resolution) + origin_x
            wy = (pt[1] * resolution) + origin_y
            
            if not self.is_blacklisted(wx, wy):
                # Spatial Filter: Check if this frontier is too close to an existing one in valid_frontiers
                is_duplicate = False
                for vx, vy, _ in valid_frontiers:
                    if math.hypot(wx - vx, wy - vy) < 0.5: # 0.5m clustering
                        is_duplicate = True
                        break
                
                if not is_duplicate:
                    # Save (x, y, SIZE)
                    valid_frontiers.append((wx, wy, length))
        
        self.get_logger().info(f"Scan: Found {len(valid_frontiers)} valid unique frontiers.")
        return valid_frontiers

    def is_blacklisted(self, x, y):
        for bx, by in self.blacklist:
            dist = math.hypot(x - bx, y - by)
            if dist < self.blacklist_radius:
                return True
        return False

    def select_best_frontier(self, frontiers, robot_pos):
        if not frontiers or not robot_pos: return None, None
        
        # 1. Sort by Euclidean distance (Pre-filter)
        candidates = []
        for fx, fy, size in frontiers:
            dist = math.hypot(fx - robot_pos[0], fy - robot_pos[1])
            candidates.append((fx, fy, size, dist))
        
        candidates.sort(key=lambda x: x[3]) 
        
        # 2. Refine Top 5 using True Path Length
        # (Calculating path for ALL is too slow, so we only check the closest few)
        top_candidates = candidates[:5]
        refined_candidates = []
        
        start_pose = PoseStamped()
        start_pose.header.frame_id = 'map'
        start_pose.header.stamp = self.get_clock().now().to_msg()
        start_pose.pose.position.x = robot_pos[0]
        start_pose.pose.position.y = robot_pos[1]
        start_pose.pose.orientation.w = 1.0

        for fx, fy, size, euc_dist in top_candidates:
            if euc_dist < self.robot_radius_ignore:
                continue # Skip too close
                
            goal_pose = PoseStamped()
            goal_pose.header.frame_id = 'map'
            goal_pose.header.stamp = self.get_clock().now().to_msg()
            goal_pose.pose.position.x = fx
            goal_pose.pose.position.y = fy
            goal_pose.pose.orientation.w = 1.0
            
            # Check True Path Distance
            path = self.navigator.getPath(start_pose, goal_pose)
            
            # Nudge Logic: If exact point is unreachable, try neighbors
            if not path:
                self.get_logger().info(f"Frontier at {fx:.2f},{fy:.2f} unreachable. Trying to nudge...")
                offsets = [(0.15, 0), (-0.15, 0), (0, 0.15), (0, -0.15), 
                           (0.15, 0.15), (-0.15, -0.15), (0.15, -0.15), (-0.15, 0.15)]
                
                for dx, dy in offsets:
                    nudge_goal = PoseStamped()
                    nudge_goal.header = goal_pose.header
                    nudge_goal.pose.position.x = fx + dx
                    nudge_goal.pose.position.y = fy + dy
                    nudge_goal.pose.orientation.w = 1.0
                    
                    path = self.navigator.getPath(start_pose, nudge_goal)
                    if path:
                        self.get_logger().info(f"Nudge succeeded! New target: {fx+dx:.2f}, {fy+dy:.2f}")
                        fx += dx
                        fy += dy
                        break
            
            if path:
                # Calculate path length
                path_len = 0.0
                if len(path.poses) > 1:
                    for i in range(len(path.poses) - 1):
                        p1 = path.poses[i].pose.position
                        p2 = path.poses[i+1].pose.position
                        path_len += math.hypot(p2.x - p1.x, p2.y - p1.y)
                
                refined_candidates.append((fx, fy, size, path_len))
            else:
                self.get_logger().warn(f"Frontier at {fx:.2f},{fy:.2f} strictly unreachable. Blacklisting.")
                self.blacklist.append((fx, fy)) # Early blacklist if all planning fails

        # Sort by TRUE PATH LENGTH (Ascending)
        refined_candidates.sort(key=lambda x: x[3])
        
        if refined_candidates:
            fx, fy, size, path_len = refined_candidates[0]
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x = fx
            goal.pose.position.y = fy
            goal.pose.orientation.w = 1.0
            return goal, (fx, fy, size)
            
        # Fallback: Unstick (Use euclidean nearest if path planning failed for top ones but others exist)
        # Or just return None and let retry logic handle it
        return None, None

    def publish_markers(self, frontiers):
        marker_array = MarkerArray()
        for i, (x, y, size) in enumerate(frontiers):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            # Scale based on size? or constant
            marker.scale.x = 0.2
            marker.scale.y = 0.2
            marker.scale.z = 0.2
            marker.color.a = 1.0
            marker.color.r = 0.0 
            marker.color.g = 1.0 
            marker.color.b = 0.0 
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.1
            marker_array.markers.append(marker)
        
        if not frontiers:
            marker = Marker()
            marker.action = 3 # DELETEALL
            marker_array.markers.append(marker)
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    explorer = FrontierExplorer()
    try:
        explorer.start_exploration()
    except KeyboardInterrupt:
        pass
    explorer.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
