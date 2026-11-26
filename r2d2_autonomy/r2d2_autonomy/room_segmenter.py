#!/usr/bin/env python3
"""
room_segmenter.py
─────────────────
Loads a saved occupancy-grid map (PGM + YAML) and segments it into individual
rooms using morphological erosion + connected-component labelling.

Algorithm
─────────
1. Load PGM → binary free-space mask
2. Erode by doorway_width to break thin passages (doorways)
3. Label connected components  →  one label per room
4. Dilate each room label back to recover full free-space within that room
5. Return list of Room objects containing the room mask + bounding rect + centroid

Usage (standalone):
    segmenter = RoomSegmenter(map_pgm_path, map_yaml_path)
    rooms = segmenter.segment()
"""

import os
import math
import yaml
import numpy as np
import cv2
from dataclasses import dataclass, field
from typing import List, Tuple


@dataclass
class Room:
    label: int
    mask: np.ndarray          # binary uint8 image, same size as map
    centroid_px: Tuple[int, int]   # (col, row) pixel centroid
    centroid_world: Tuple[float, float]  # (x, y) in map frame metres
    area_px: int
    bbox: Tuple[int, int, int, int]  # (x, y, w, h) pixel bounding box


class RoomSegmenter:
    # Gray values in PGM from ROS map_server
    FREE_THRESH      = 230   # pixel >= this → free
    OCCUPIED_THRESH  = 65    # pixel <= this → occupied
    # (between the two = unknown)

    def __init__(self, pgm_path: str, yaml_path: str,
                 doorway_width_m: float = 0.70,
                 min_room_area_m2: float = 0.30):
        """
        Parameters
        ----------
        pgm_path        : absolute path to the .pgm map image
        yaml_path       : absolute path to the .yaml map metadata
        doorway_width_m : erosion radius used to separate rooms (default 70 cm)
        min_room_area_m2: ignore regions smaller than this (default 0.3 m²)
        """
        self.pgm_path        = pgm_path
        self.yaml_path       = yaml_path
        self.doorway_width_m = doorway_width_m
        self.min_room_area_m2 = min_room_area_m2

        # Loaded later
        self.resolution  = None   # m/px
        self.origin      = None   # [x, y, theta]
        self.map_image   = None   # raw PGM (H×W uint8)
        self.free_mask   = None   # binary free-space

    # ──────────────────────────────────────────────────────────────────────
    def load(self):
        """Load PGM + YAML.  Must be called before segment()."""
        # --- YAML ---
        with open(self.yaml_path, 'r') as f:
            meta = yaml.safe_load(f)
        self.resolution = float(meta['resolution'])
        self.origin     = meta['origin']          # [x, y, yaw]

        # --- PGM ---
        # The yaml 'image' field may be relative to the yaml file
        img_path = meta.get('image', '')
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(self.yaml_path), img_path)
        self.map_image = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
        if self.map_image is None:
            raise FileNotFoundError(f"Cannot load map image: {img_path}")

        # Image rows start at the top, while occupancy grid rows start at the bottom.
        self.map_image = cv2.flip(self.map_image, 0)

        # Free-space binary mask
        self.free_mask = (self.map_image >= self.FREE_THRESH).astype(np.uint8) * 255

    # ──────────────────────────────────────────────────────────────────────
    def segment(self) -> List[Room]:
        """
        Run room segmentation.  Calls load() if not already done.

        Returns
        -------
        List[Room] sorted by area descending (largest room first).
        """
        if self.free_mask is None:
            self.load()

        res = self.resolution
        # Erosion kernel radius in pixels
        erode_px = max(1, int(math.ceil(self.doorway_width_m / res)))
        kernel   = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * erode_px + 1, 2 * erode_px + 1))

        # Step 1 – erode to disconnect rooms through doorways
        eroded = cv2.erode(self.free_mask, kernel, iterations=1)

        # Step 2 – label connected components on eroded image
        num_labels, label_img = cv2.connectedComponents(eroded, connectivity=8)

        # Step 3 – dilate each label back to recover full room extent
        min_area_px = int(self.min_room_area_m2 / (res * res))
        rooms: List[Room] = []

        for lbl in range(1, num_labels):       # 0 = background
            # Binary mask for this eroded blob
            blob = (label_img == lbl).astype(np.uint8) * 255

            # Dilate back to recover full room extent; bitwise_and with
            # free_mask below prevents leaking outside walls.
            recover_px = erode_px
            rec_kernel = cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (2 * recover_px + 1, 2 * recover_px + 1))
            dilated = cv2.dilate(blob, rec_kernel, iterations=1)

            # Keep only pixels that are also free
            room_mask = cv2.bitwise_and(dilated, self.free_mask)

            area_px = int(np.count_nonzero(room_mask))
            if area_px < min_area_px:
                continue

            # Centroid
            M = cv2.moments(room_mask)
            if M['m00'] == 0:
                continue
            cx_px = M['m10'] / M['m00']
            cy_px = M['m01'] / M['m00']

            cx_w, cy_w = self.pixel_to_world(cx_px, cy_px)

            # Bounding box
            x, y, w, h = cv2.boundingRect(room_mask)

            rooms.append(Room(
                label        = lbl,
                mask         = room_mask,
                centroid_px  = (int(cx_px), int(cy_px)),
                centroid_world = (cx_w, cy_w),
                area_px      = area_px,
                bbox         = (x, y, w, h),
            ))

        # Sort largest room first
        rooms.sort(key=lambda r: r.area_px, reverse=True)

        # Re-index labels 1..N
        for i, r in enumerate(rooms):
            r.label = i + 1

        return rooms

    # ──────────────────────────────────────────────────────────────────────
    def pixel_to_world(self, col: float, row: float) -> Tuple[float, float]:
        """
        Convert a pixel center in the flipped image to world coordinates.
        """
        ox, oy, yaw = self.origin
        dx = (col + 0.5) * self.resolution
        dy = (row + 0.5) * self.resolution
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        return (ox + dx * cos_yaw - dy * sin_yaw,
                oy + dx * sin_yaw + dy * cos_yaw)

    def world_to_pixel(self, x: float, y: float) -> Tuple[int, int]:
        """Return the grid cell containing the world position."""
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        col = math.floor((dx * cos_yaw + dy * sin_yaw) / self.resolution)
        row = math.floor((-dx * sin_yaw + dy * cos_yaw) / self.resolution)
        return (col, row)
