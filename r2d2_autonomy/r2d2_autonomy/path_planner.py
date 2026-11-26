#!/usr/bin/env python3
"""
path_planner.py
───────────────
Generates a boustrophedon (zigzag) coverage path for a single room mask.

Algorithm
─────────
1. Erode room mask by robot_radius  →  safe navigation zone
2. Determine dominant axis (horizontal vs vertical) from bounding rect
3. Sweep perpendicular strips spaced coverage_width apart
4. Each strip: find free pixel extents, inset endpoints, add two waypoints
5. Alternate direction each strip (boustrophedon)
6. Return ordered list of Waypoint(x, y, yaw) in world metres

The output is intentionally pure-Python / numpy — no ROS dependencies —
so it can be unit-tested offline and called from coverage_executor.py.
"""

import math
import numpy as np
import cv2
from dataclasses import dataclass
from typing import List, Optional, Tuple

from r2d2_autonomy.room_segmenter import Room, RoomSegmenter


@dataclass
class Waypoint:
    x:   float   # world metres
    y:   float   # world metres
    yaw: float   # radians — robot heading at this waypoint
    ends_sweep: bool = False


class BoustrophedonPlanner:
    def __init__(self,
                 coverage_width_m: float = 0.35,
                 robot_radius_m:   float = 0.25,
                 endpoint_inset_m: float = 0.05):
        """
        Parameters
        ----------
        coverage_width_m : distance between parallel sweep lines (m)
        robot_radius_m   : safety erosion from walls (m)
        endpoint_inset_m : pull waypoint inward from edge by this amount (m)
        """
        self.coverage_width_m = coverage_width_m
        self.robot_radius_m   = robot_radius_m
        self.endpoint_inset_m = endpoint_inset_m

    # ──────────────────────────────────────────────────────────────────────
    def plan(self, room: Room, segmenter: RoomSegmenter) -> List[Waypoint]:
        """
        Generate boustrophedon waypoints for *room*.

        Parameters
        ----------
        room       : Room object from RoomSegmenter.segment()
        segmenter  : the same RoomSegmenter used to produce *room*
                     (needed for coordinate conversions)

        Returns
        -------
        Ordered list of Waypoint.  Empty if room is too small to clean.
        """
        res = segmenter.resolution

        # ── Step 1: safe zone (erode by robot_radius) ──────────────────────
        erode_px = max(1, int(math.ceil(self.robot_radius_m / res)))
        kernel   = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * erode_px + 1, 2 * erode_px + 1))
        safe_mask = cv2.erode(
            room.mask, kernel, iterations=1,
            borderType=cv2.BORDER_CONSTANT, borderValue=0,
        )

        _, _, width, height = room.bbox
        horizontal = width >= height
        scanlines = safe_mask if horizontal else safe_mask.T
        nonempty = np.flatnonzero(np.any(scanlines, axis=1))
        if nonempty.size == 0:
            return []

        step = max(1, int(round(self.coverage_width_m / res)))
        inset = max(1, int(round(self.endpoint_inset_m / res)))
        first, last = int(nonempty[0]), int(nonempty[-1])
        strips = list(range(first, last + 1, step))
        if strips[-1] != last:
            strips.append(last)

        waypoints: List[Waypoint] = []
        forward = True
        for strip in strips:
            cells = np.flatnonzero(scanlines[strip])
            if cells.size == 0:
                continue
            runs = np.split(cells, np.flatnonzero(np.diff(cells) > 1) + 1)
            if not forward:
                runs.reverse()

            if horizontal:
                yaw = 0.0 if forward else math.pi
            else:
                yaw = math.pi / 2.0 if forward else -math.pi / 2.0
            yaw = math.remainder(yaw + segmenter.origin[2], math.tau)
            for run in runs:
                start, end = int(run[0]), int(run[-1])
                if start + inset < end - inset:
                    start += inset
                    end -= inset
                endpoints = (start, end) if forward else (end, start)
                if start == end:
                    endpoints = (start,)
                for cell in endpoints:
                    col, row = (cell, strip) if horizontal else (strip, cell)
                    x, y = segmenter.pixel_to_world(col, row)
                    waypoints.append(Waypoint(x, y, yaw, ends_sweep=len(endpoints) == 2
                                              and cell == endpoints[-1]))

            forward = not forward

        return waypoints

    # ──────────────────────────────────────────────────────────────────────
    def plan_all_rooms(self,
                       rooms: List[Room],
                       segmenter: RoomSegmenter,
                       robot_pos: Optional[Tuple[float, float]] = None
                       ) -> List[Tuple[Room, List[Waypoint]]]:
        """
        Plan paths for all rooms and order them with nearest-neighbour greedy
        strategy starting from *robot_pos* (world x, y).

        Returns
        -------
        List of (Room, [Waypoint]) in visitation order.
        """
        plans = []
        for room in rooms:
            wps = self.plan(room, segmenter)
            if wps:
                plans.append([room, wps])

        if not plans:
            return []

        # Nearest-neighbour ordering
        if robot_pos is None:
            return [(r, w) for r, w in plans]

        ordered = []
        remaining = list(plans)
        cur_x, cur_y = robot_pos

        while remaining:
            best_idx = 0
            best_dist = math.inf
            for i, (room, wps) in enumerate(remaining):
                # Use first waypoint (actual entry point) instead of centroid
                rx, ry = wps[0].x, wps[0].y
                d = math.hypot(rx - cur_x, ry - cur_y)
                if d < best_dist:
                    best_dist = d
                    best_idx  = i
            chosen_room, chosen_wps = remaining.pop(best_idx)
            ordered.append((chosen_room, chosen_wps))
            # next departure = last waypoint of this room
            cur_x, cur_y = chosen_wps[-1].x, chosen_wps[-1].y

        return ordered
