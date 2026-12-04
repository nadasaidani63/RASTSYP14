"""Occupancy grids, LiDAR-style reveal and grid path planning for the standalone simulator.

Values follow ROS ``OccupancyGrid``: -1 unknown, 0 free, 100 occupied.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import math
from typing import Iterable, Sequence

Point = tuple[float, float]
Cell = tuple[int, int]

UNKNOWN, FREE, OCCUPIED = -1, 0, 100
_NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
               (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


@dataclass
class Grid:
    width: int
    height: int
    resolution: float
    origin: Point
    data: list[int] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.data:
            self.data = [UNKNOWN] * (self.width * self.height)

    # -- coordinates ------------------------------------------------------
    def cell(self, point: Point) -> Cell:
        return (math.floor((point[0] - self.origin[0]) / self.resolution),
                math.floor((point[1] - self.origin[1]) / self.resolution))

    def centre(self, cell: Cell) -> Point:
        return (self.origin[0] + (cell[0] + 0.5) * self.resolution,
                self.origin[1] + (cell[1] + 0.5) * self.resolution)

    def inside(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def get(self, cell: Cell) -> int:
        return self.data[cell[1] * self.width + cell[0]] if self.inside(cell) else UNKNOWN

    def set(self, cell: Cell, value: int) -> None:
        if self.inside(cell):
            self.data[cell[1] * self.width + cell[0]] = value

    def copy(self) -> "Grid":
        return Grid(self.width, self.height, self.resolution, self.origin, list(self.data))

    def known_fraction(self) -> float:
        return sum(1 for v in self.data if v >= 0) / len(self.data)


def ground_truth(walls: Iterable[tuple[float, float, float, float]], bounds: tuple[float, float, float, float],
                 resolution: float = 0.1) -> Grid:
    """Rasterise axis-aligned walls ``(cx, cy, width, height)`` into a free/occupied grid."""
    min_x, min_y, max_x, max_y = bounds
    grid = Grid(math.ceil((max_x - min_x) / resolution), math.ceil((max_y - min_y) / resolution),
                resolution, (min_x, min_y))
    grid.data = [FREE] * (grid.width * grid.height)
    for cx, cy, w, h in walls:
        x0, y0 = grid.cell((cx - w / 2, cy - h / 2))
        x1, y1 = grid.cell((cx + w / 2, cy + h / 2))
        for y in range(max(0, y0), min(grid.height, y1 + 1)):
            for x in range(max(0, x0), min(grid.width, x1 + 1)):
                grid.data[y * grid.width + x] = OCCUPIED
    return grid


def reveal(known: Grid, truth: Grid, origin: Point, max_range: float = 5.0, rays: int = 144) -> int:
    """Copy what a 2D LiDAR at ``origin`` would see from ``truth`` into ``known``.

    Returns the number of newly known cells.
    """
    step = known.resolution * 0.5
    steps = int(max_range / step)
    added = 0
    for i in range(rays):
        angle = 2 * math.pi * i / rays
        dx, dy = math.cos(angle) * step, math.sin(angle) * step
        x, y = origin
        for _ in range(steps):
            x += dx
            y += dy
            cell = known.cell((x, y))
            if not known.inside(cell):
                break
            value = truth.get(cell)
            if known.get(cell) == UNKNOWN:
                known.set(cell, value)
                added += 1
            if value == OCCUPIED:
                break
    return added


def blocked_cells(grid: Grid, clearance: float, unknown_blocks: bool,
                  discs: Sequence[tuple[float, float, float]] = ()) -> bytearray:
    """Cells a robot centre may not occupy: inflated obstacles, optional unknown, keep-out discs."""
    blocked = bytearray(grid.width * grid.height)
    radius = math.ceil(clearance / grid.resolution)
    offsets = [(dx, dy) for dy in range(-radius, radius + 1) for dx in range(-radius, radius + 1)
               if math.hypot(dx, dy) <= radius]
    w, h = grid.width, grid.height
    for index, value in enumerate(grid.data):
        if value == OCCUPIED:
            x, y = index % w, index // w
            for dx, dy in offsets:
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h:
                    blocked[ny * w + nx] = 1
        elif value == UNKNOWN and unknown_blocks:
            blocked[index] = 1
    for hx, hy, r in discs:
        cx, cy = grid.cell((hx, hy))
        cr = math.ceil(r / grid.resolution)
        for y in range(max(0, cy - cr), min(h, cy + cr + 1)):
            for x in range(max(0, cx - cr), min(w, cx + cr + 1)):
                if math.dist(grid.centre((x, y)), (hx, hy)) <= r:
                    blocked[y * w + x] = 1
    return blocked


def _nearest_open(grid: Grid, blocked: bytearray, cell: Cell, max_cells: int = 8) -> Cell | None:
    best = None
    for dy in range(-max_cells, max_cells + 1):
        for dx in range(-max_cells, max_cells + 1):
            c = (cell[0] + dx, cell[1] + dy)
            if grid.inside(c) and not blocked[c[1] * grid.width + c[0]]:
                d = dx * dx + dy * dy
                if best is None or d < best[0]:
                    best = (d, c)
    return None if best is None else best[1]


def distances(grid: Grid, blocked: bytearray, start: Point) -> tuple[dict[Cell, float], dict[Cell, Cell], Cell | None]:
    """Dijkstra from ``start`` over unblocked cells (8-connected). Returns costs, parents, start cell."""
    begin = grid.cell(start)
    if not grid.inside(begin) or blocked[begin[1] * grid.width + begin[0]]:
        begin = _nearest_open(grid, blocked, begin)
        if begin is None:
            return {}, {}, None
    cost: dict[Cell, float] = {begin: 0.0}
    parent: dict[Cell, Cell] = {}
    queue = [(0.0, begin)]
    w, h = grid.width, grid.height
    while queue:
        c, (x, y) = heapq.heappop(queue)
        if c > cost[(x, y)]:
            continue
        for dx, dy, step in _NEIGHBOURS:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h) or blocked[ny * w + nx]:
                continue
            if dx and dy and (blocked[y * w + nx] or blocked[ny * w + x]):
                continue  # no corner cutting
            n = c + step
            if n < cost.get((nx, ny), math.inf):
                cost[(nx, ny)] = n
                parent[(nx, ny)] = (x, y)
                heapq.heappush(queue, (n, (nx, ny)))
    return cost, parent, begin


def trace(grid: Grid, parent: dict[Cell, Cell], goal: Cell) -> list[Point]:
    cells = [goal]
    while cells[-1] in parent:
        cells.append(parent[cells[-1]])
    cells.reverse()
    return simplify([grid.centre(c) for c in cells])


def simplify(points: list[Point], tolerance: float = 0.05) -> list[Point]:
    """Drop collinear intermediate points (keeps every turn)."""
    if len(points) < 3:
        return points
    out = [points[0]]
    for a, b in zip(points[1:], points[2:]):
        o = out[-1]
        cross = (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        if abs(cross) > tolerance * math.dist(o, b):
            out.append(a)
    out.append(points[-1])
    return out


def plan(grid: Grid, blocked: bytearray, start: Point, goal: Point) -> list[Point] | None:
    """Shortest 8-connected path from ``start`` to the open cell nearest ``goal``."""
    cost, parent, begin = distances(grid, blocked, start)
    if begin is None:
        return None
    target = grid.cell(goal)
    if target not in cost:
        target = _nearest_open(grid, blocked, target, 6)
        if target is None or target not in cost:
            return None
    return trace(grid, parent, target)


def path_length(points: Sequence[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
