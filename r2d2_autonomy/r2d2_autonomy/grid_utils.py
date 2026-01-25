import numpy as np
import cv2
import math

class GridUtils:
    @staticmethod
    def get_rooms(occupancy_grid, width, height, resolution):
        """
        Segment the map into rooms using morphological erosion.
        Returns:
            labeled_map: 2D array where each pixel has a room ID (1..N).
            num_rooms: Total number of rooms found.
            erosion_px: Amount eroded (pixels).
        """
        # 1. Convert to Image
        grid = np.array(occupancy_grid, dtype=np.int8).reshape((height, width))
        
        # Free space = 0 (in ROS msg), Unknown = -1, Occupied = 100
        # Create binary mask: Free = 255, Wall/Unknown = 0
        free_mask = (grid == 0).astype(np.uint8) * 255
        
        # 2. Erode to separate connected rooms (Doorway pinch points)
        # Standard door = 80cm. We need to erode enough to close an 80cm gap.
        # Metric size needed = ~40-50cm radius erosion.
        
        erosion_metric = 0.35 # 35cm erosion -> closes 70cm gap
        erosion_px = int(erosion_metric / resolution) 
        if erosion_px < 3: erosion_px = 3
        
        kernel = np.ones((erosion_px, erosion_px), np.uint8)
        eroded = cv2.erode(free_mask, kernel, iterations=1)
        
        # 3. Find Connected Components (Rooms)
        num_labels, labels_im = cv2.connectedComponents(eroded)
        
        return labels_im, num_labels, erosion_px

    @staticmethod
    def generate_zigzag(room_mask, resolution, coverage_width):
        """
        Generate a Boustrophedon (Zigzag) path for a given binary mask.
        """
        y_indices, x_indices = np.where(room_mask == 255)
        if len(x_indices) == 0: return []
        
        min_x, max_x = np.min(x_indices), np.max(x_indices)
        min_y, max_y = np.min(y_indices), np.max(y_indices)
        
        # Step size in pixels
        step_px = int(coverage_width / resolution)
        if step_px < 1: step_px = 1
        
        waypoints = []
        direction = 1 # 1 = L->R, -1 = R->L
        
        for y in range(min_y, max_y + 1, step_px):
            # Row slice
            if y >= room_mask.shape[0]: break
            
            row = room_mask[y, min_x:max_x+1]
            offset_x = min_x
            
            # Find continuous segments of Free Space in this row
            segments = []
            segment_start = -1
            
            for i, val in enumerate(row):
                if val == 255:
                    if segment_start == -1: segment_start = i
                else:
                    if segment_start != -1:
                        segments.append((segment_start + offset_x, i - 1 + offset_x))
                        segment_start = -1
            
            if segment_start != -1:
                segments.append((segment_start + offset_x, len(row) - 1 + offset_x))
                
            # Add waypoints
            if not segments: continue
            
            row_points = []
            for start, end in segments:
                row_points.append((start, y))
                row_points.append((end, y))
                
            if direction == 1:
                waypoints.extend(row_points)
            else:
                waypoints.extend(reversed(row_points))
                
            direction *= -1
            
        return waypoints
