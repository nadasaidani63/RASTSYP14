"""Writer-only entrance geometry, independent of ROS and the shared SLAM map."""
from __future__ import annotations

import json
import math


def padded_footprint(value: str, padding: float) -> tuple[tuple[float, float], ...]:
    points = json.loads(value)
    if len(points) < 3 or not math.isfinite(padding) or padding < 0:
        raise ValueError("A footprint needs at least three vertices and nonnegative padding")
    result = []
    for point in points:
        if len(point) != 2 or not all(math.isfinite(v) for v in point):
            raise ValueError("Footprint vertices must be finite (x, y) pairs")
        # Same per-axis padding convention as nav2_costmap_2d::padFootprint.
        result.append(tuple(v + math.copysign(padding, v) for v in point))
    return tuple(result)


def footprint_min_x(center_x: float, yaw: float, footprint) -> float:
    """Minimum world x of the complete polygon at a particular heading."""
    c, s = math.cos(yaw), math.sin(yaw)
    return min(center_x + x * c - y * s for x, y in footprint)


def rotation_safe_center_x(entrance_x: float, footprint, goal_tolerance: float) -> float:
    """Allow every heading, including goal-position tolerance toward the entrance.

    The circumradius is the exact maximum support of this polygon over all
    orientations, not an empirically chosen buffer.
    """
    if not math.isfinite(entrance_x) or not math.isfinite(goal_tolerance) or goal_tolerance < 0:
        raise ValueError("Entrance and nonnegative goal tolerance must be finite")
    return entrance_x + max(math.hypot(x, y) for x, y in footprint) + goal_tolerance


def entrance_mask(width: int, height: int, resolution: float, origin_x: float,
                  entrance_x: float) -> list[int]:
    """Lethal half-plane for a map-aligned Nav2 StaticLayer.

    Mark every cell touching the forbidden half-plane. Half a cell diagonal
    also covers center sampling when the rolling odom costmap resamples this
    map through a rotated TF. Allowed cells are unknown, so merging with max
    preserves the SLAM map's unknowns and existing obstacles.
    """
    if width <= 0 or height <= 0 or not all(math.isfinite(v) for v in
            (resolution, origin_x, entrance_x)) or resolution <= 0:
        raise ValueError("Invalid occupancy-grid geometry")
    limit = entrance_x + resolution / math.sqrt(2.0)
    columns = [100 if origin_x + x * resolution < limit else -1 for x in range(width)]
    return columns * height


# --- Arena floor box (real demonstration arena; optional) ---------------------------------
# A box (min_x, min_y, max_x, max_y) in the map frame. The arena has open sides, so without
# it the Writer would explore whatever the LiDAR sees beyond the floor. NaN bounds = no box.

def arena_box(min_x: float, max_x: float, min_y: float, max_y: float):
    """Validated box, or None when the arena box is turned off (any bound NaN)."""
    values = (min_x, max_x, min_y, max_y)
    if any(math.isnan(v) for v in values):
        return None
    if not all(math.isfinite(v) for v in values) or min_x >= max_x or min_y >= max_y:
        raise ValueError("Arena box needs finite bounds with min < max")
    return (min_x, min_y, max_x, max_y)


def _cell_outside(cx: float, cy: float, box, margin: float) -> bool:
    min_x, min_y, max_x, max_y = box
    return cx < min_x + margin or cx > max_x - margin or cy < min_y + margin or cy > max_y - margin


def boundary_mask(width: int, height: int, resolution: float, origin_x: float, origin_y: float,
                  entrance_x: float, box=None) -> list[int]:
    """Entrance half-plane plus, with a box, every cell touching the outside of the arena."""
    data = entrance_mask(width, height, resolution, origin_x, entrance_x)
    if box is None:
        return data
    # Same half-cell-diagonal margin as the entrance line, towards the inside of the box.
    margin = -resolution / math.sqrt(2.0)
    for y in range(height):
        cy = origin_y + (y + 0.5) * resolution
        row = y * width
        for x in range(width):
            if _cell_outside(origin_x + (x + 0.5) * resolution, cy, box, -margin):
                data[row + x] = 100
    return data


def clip_to_box(data, width: int, height: int, resolution: float, origin_x: float, origin_y: float,
                box) -> list[int]:
    """Copy of an occupancy grid with every cell centred outside the box marked occupied.

    Free space next to the arena edge then borders an obstacle, not unknown space, so it is
    no longer a frontier: exploration ends when the arena floor is mapped.
    """
    out = list(data)
    if box is None:
        return out
    for y in range(height):
        cy = origin_y + (y + 0.5) * resolution
        row = y * width
        for x in range(width):
            if _cell_outside(origin_x + (x + 0.5) * resolution, cy, box, 0.0):
                out[row + x] = 100
    return out
