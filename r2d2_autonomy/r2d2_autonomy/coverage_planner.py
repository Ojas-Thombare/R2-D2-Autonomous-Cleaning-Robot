#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import QoSProfile, DurabilityPolicy
import numpy as np
import cv2
import math

from r2d2_autonomy.grid_utils import GridUtils

class CoveragePlanner(Node):
    def __init__(self):
        super().__init__('coverage_planner')
        self.get_logger().info("Coverage Planner (Static Map Mode) Started")

        self.navigator = BasicNavigator()
        
        # Config
        self.coverage_width = 0.35 # Slightly wider than robot width to ensure overlap
        
        # State
        self.map_data = None
        self.map_info = None
        
        # QoS (Transient Local for Map - Critical for Static Maps)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, map_qos)
        self.path_pub = self.create_publisher(Path, 'coverage_path', 10)
        
        self.plan_complete = False

    def map_callback(self, msg):
        if self.plan_complete: return # Only plan once
        
        self.map_data = msg.data
        self.map_info = msg.info
        self.get_logger().info("Map received! Starting Room-by-Room Cleaning Plan...")
        self.plan_and_execute()
        self.plan_complete = True

    def plan_and_execute(self):
        if not self.map_data: return
        
        # 1. Segment Map into Rooms
        self.get_logger().info("Segmenting Map into Rooms...")
        labels, num_rooms, erosion_val = GridUtils.get_rooms(
            self.map_data, 
            self.map_info.width, 
            self.map_info.height, 
            self.map_info.resolution
        )
        
        actual_rooms = num_rooms - 1
        self.get_logger().info(f"Analysis complete: Found {actual_rooms} distinct areas to clean.")
        
        if actual_rooms == 0:
            self.get_logger().warn("No cleanable rooms found! Is the map too small or obstructed?")
            return

        # 2. Plan path for each room
        full_poses = []
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        res = self.map_info.resolution
        
        # Iterate rooms (1 to N)
        for room_id in range(1, num_rooms):
            # Extract Mask
            room_mask = np.zeros_like(labels, dtype=np.uint8)
            room_mask[labels == room_id] = 255
            
            # Dilate back to recover size (recover from erosion)
            kernel = np.ones((erosion_val, erosion_val), np.uint8)
            room_mask = cv2.dilate(room_mask, kernel, iterations=1)
            
            # Generate Zigzag
            waypoints = GridUtils.generate_zigzag(room_mask, res, self.coverage_width)
            
            self.get_logger().info(f"Room {room_id}: Generated {len(waypoints)} waypoints.")
            
            # Convert to Poses
            for px, py in waypoints:
                p = PoseStamped()
                p.header.frame_id = 'map'
                p.pose.position.x = (px * res) + origin_x
                p.pose.position.y = (py * res) + origin_y
                p.pose.orientation.w = 1.0
                full_poses.append(p)
                
        # 3. Publish and Execute
        if full_poses:
            self.get_logger().info(f"Total Plan: {len(full_poses)} waypoints. Publishing visualization...")
            self.publish_path(full_poses)
            
            self.get_logger().info("Starting Navigation...")
            self.navigator.followWaypoints(full_poses)
            
            while not self.navigator.isTaskComplete():
                pass
                
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                 self.get_logger().info("Cleaning Complete! ✨")
            else:
                 self.get_logger().warn(f"Cleaning Cancelled or Failed (Result: {result})")
        else:
            self.get_logger().warn("No reachable cleaning path found inside the rooms.")

    def publish_path(self, poses):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.poses = poses
        self.path_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
