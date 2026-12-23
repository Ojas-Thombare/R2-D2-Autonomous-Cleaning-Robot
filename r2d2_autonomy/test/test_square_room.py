"""Offline regression for the published square-room benchmark."""
from pathlib import Path
import numpy as np
from r2d2_autonomy.path_planner import BoustrophedonPlanner
from r2d2_autonomy.room_segmenter import RoomSegmenter

ROOT = Path(__file__).resolve().parents[2]
MAPS = ROOT / 'r2d2_navigation' / 'maps'


def square_plan():
    segmenter = RoomSegmenter(str(MAPS / 'square_room.pgm'),
                              str(MAPS / 'square_room.yaml'),
                              doorway_width_m=0.70)
    segmenter.load()
    rooms = segmenter.segment()
    planner = BoustrophedonPlanner(coverage_width_m=0.35, robot_radius_m=0.65)
    plans = planner.plan_all_rooms(rooms, segmenter, robot_pos=(2.5, 1.5))
    return segmenter, rooms, [wp for _, waypoints in plans for wp in waypoints]


def test_square_room_waypoint_count():
    _, rooms, waypoints = square_plan()
    assert len(rooms) == 1
    assert len(waypoints) == 46
    assert sum(wp.ends_sweep for wp in waypoints) == 23


def test_waypoints_remain_in_known_free_space():
    segmenter, _, waypoints = square_plan()
    for wp in waypoints:
        col, row = segmenter.world_to_pixel(wp.x, wp.y)
        assert segmenter.free_mask[int(round(row)), int(round(col))] != 0


def test_sweeps_alternate():
    _, _, waypoints = square_plan()
    directions = [np.sign(b.x-a.x) for a,b in zip(waypoints[::2],waypoints[1::2])]
    assert all(a == -b for a,b in zip(directions,directions[1:]))
