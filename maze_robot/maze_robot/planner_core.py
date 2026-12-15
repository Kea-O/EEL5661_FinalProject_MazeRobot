"""Grid path planning on the SLAM map: A* to a goal, or to the nearest frontier.

This module has no ROS imports, so it can be tested on any machine with numpy
and scipy. planner_node.py wraps it in a ROS 2 node.

Map values follow nav_msgs/OccupancyGrid: -1 = unknown, 0-100 = occupancy
probability. A cell is a wall when its value is at least occupied_threshold.

How a plan is made:
  1. Cost map: every cell closer to a wall than the robot's radius (plus a
     safety margin) is blocked. Cells a little farther away cost extra, so the
     path stays near the middle of each corridor.
  2. Goal: either a given point (the AprilTag, or a goal clicked in RViz), or,
     when exploring, the nearest "frontier": a reachable known-free cell next
     to unexplored space.
  3. Search: A* over the grid, moving to any of the 8 neighbouring cells.
"""

from dataclasses import dataclass
import heapq
import math

import numpy as np
from scipy import ndimage

SQRT2 = math.sqrt(2.0)
# (dx, dy, step length in cells)
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


@dataclass
class PlannerConfig:
    """Tuning parameters. Defaults suit a TurtleBot 4 (about 34 cm across)."""

    robot_radius: float = 0.18       # m
    safety_margin: float = 0.04      # m, extra clearance from walls
    wall_cost_distance: float = 0.25  # m past the blocked zone where cells cost extra
    wall_cost_weight: float = 5.0    # how strongly the path avoids walls
    occupied_threshold: int = 65     # map value counted as a wall
    allow_unknown: bool = True       # may plan through unexplored cells
    unknown_cost: float = 3.0        # cost multiplier for unexplored cells
    min_frontier_size: int = 6       # cells; smaller frontier patches are ignored
    frontier_blacklist_radius: float = 0.30  # m
    goal_search_radius: float = 0.40  # m, how far to move a blocked goal


class CostMap:
    """Traversability and cost for each cell of an occupancy grid."""

    def __init__(self, values, resolution, origin, config=None):
        self.config = cfg = config or PlannerConfig()
        self.values = np.asarray(values, dtype=np.int16)
        self.height, self.width = self.values.shape
        self.resolution = float(resolution)
        self.origin = np.asarray(origin, dtype=float)

        self.occupied = self.values >= cfg.occupied_threshold
        self.unknown = self.values < 0
        self.known_free = ~self.occupied & ~self.unknown

        # Distance from every cell to the nearest wall cell, in metres.
        if self.occupied.any():
            self.wall_distance = ndimage.distance_transform_edt(~self.occupied) * self.resolution
        else:
            self.wall_distance = np.full(self.values.shape, np.inf)

        inflation = cfg.robot_radius + cfg.safety_margin
        self.blocked = self.wall_distance <= inflation
        if not cfg.allow_unknown:
            self.blocked |= self.unknown

        near = np.clip((inflation + cfg.wall_cost_distance - self.wall_distance)
                       / cfg.wall_cost_distance, 0.0, 1.0)
        self.cost = 1.0 + cfg.wall_cost_weight * near
        self.cost[self.unknown] *= cfg.unknown_cost

    # ----------------------------------------------------------- conversions

    def world_to_cell(self, x, y):
        ix = int(math.floor((x - self.origin[0]) / self.resolution))
        iy = int(math.floor((y - self.origin[1]) / self.resolution))
        return ix, iy

    def cell_to_world(self, ix, iy):
        return ((ix + 0.5) * self.resolution + self.origin[0],
                (iy + 0.5) * self.resolution + self.origin[1])

    def in_bounds(self, ix, iy):
        return 0 <= ix < self.width and 0 <= iy < self.height

    def cells_to_world(self, cells):
        cells = np.asarray(cells, dtype=float)
        return (cells + 0.5) * self.resolution + self.origin

    # ------------------------------------------------------------- frontiers

    def frontier_mask(self):
        """Reachable known-free cells that touch unexplored space."""
        unknown_nearby = ndimage.binary_dilation(self.unknown, structure=np.ones((3, 3), bool))
        frontier = self.known_free & ~self.blocked & unknown_nearby
        labels, count = ndimage.label(frontier, structure=np.ones((3, 3), bool))
        if count == 0:
            return frontier
        sizes = ndimage.sum(frontier, labels, index=np.arange(1, count + 1))
        keep = np.zeros(count + 1, bool)
        keep[1:] = sizes >= self.config.min_frontier_size
        return keep[labels]


class Planner:
    """A* and frontier search over a CostMap."""

    def __init__(self, costmap):
        self.map = costmap

    def _start_passable(self, start):
        """Blocked mask, relaxed if the robot itself is inside the blocked zone.

        After a bumpy turn the robot can end up closer to a wall than the
        inflation allows. Then only cells right next to walls stay blocked,
        so the robot can still plan its way back out.
        """
        blocked = self.map.blocked
        if blocked[start[1], start[0]]:
            blocked = self.map.wall_distance <= max(self.map.resolution, 0.5 * self.map.config.robot_radius)
        return ~blocked

    def nearest_free_cell(self, cell, passable, radius_m):
        """Closest passable cell to `cell` within radius_m, or None."""
        r = int(math.ceil(radius_m / self.map.resolution))
        x0, x1 = max(cell[0] - r, 0), min(cell[0] + r + 1, self.map.width)
        y0, y1 = max(cell[1] - r, 0), min(cell[1] + r + 1, self.map.height)
        iy, ix = np.nonzero(passable[y0:y1, x0:x1])
        if len(ix) == 0:
            return None
        ix, iy = ix + x0, iy + y0
        d2 = (ix - cell[0]) ** 2 + (iy - cell[1]) ** 2
        best = int(d2.argmin())
        if d2[best] > r * r:
            return None
        return int(ix[best]), int(iy[best])

    def _search(self, start, passable, goal=None, goal_mask=None):
        """A* to `goal` (a cell), or Dijkstra to the nearest cell in goal_mask."""
        W, H = self.map.width, self.map.height
        cost = self.map.cost.reshape(-1)
        passable_flat = passable.reshape(-1)
        goal_flat = goal_mask.reshape(-1) if goal_mask is not None else None
        g = np.full(W * H, np.inf)
        parent = np.full(W * H, -1, dtype=np.int64)

        def heuristic(ix, iy):
            if goal is None:
                return 0.0
            dx, dy = abs(ix - goal[0]), abs(iy - goal[1])
            return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)  # octile distance

        start_idx = start[1] * W + start[0]
        goal_idx = goal[1] * W + goal[0] if goal is not None else -1
        g[start_idx] = 0.0
        heap = [(heuristic(*start), 0.0, start_idx)]
        found = -1
        while heap:
            _, gc, idx = heapq.heappop(heap)
            if gc > g[idx]:
                continue
            if idx == goal_idx or (goal_flat is not None and goal_flat[idx]):
                found = idx
                break
            ix, iy = idx % W, idx // W
            for dx, dy, step in NEIGHBOURS:
                nx, ny = ix + dx, iy + dy
                if not (0 <= nx < W and 0 <= ny < H):
                    continue
                n = ny * W + nx
                if not passable_flat[n]:
                    continue
                # No squeezing diagonally between two blocked cells.
                if dx and dy and not (passable_flat[iy * W + nx] and passable_flat[ny * W + ix]):
                    continue
                ng = gc + step * cost[n]
                if ng < g[n]:
                    g[n] = ng
                    parent[n] = idx
                    heapq.heappush(heap, (ng + heuristic(nx, ny), ng, n))
        if found < 0:
            return None
        cells = []
        idx = found
        while idx >= 0:
            cells.append((idx % W, idx // W))
            idx = parent[idx]
        return cells[::-1]

    def plan_to_goal(self, start_xy, goal_xy):
        """World-coordinate path (N, 2) from start to goal, or None."""
        start = self.map.world_to_cell(*start_xy)
        goal = self.map.world_to_cell(*goal_xy)
        if not (self.map.in_bounds(*start) and self.map.in_bounds(*goal)):
            return None
        passable = self._start_passable(start)
        passable[start[1], start[0]] = True
        if not passable[goal[1], goal[0]]:
            goal = self.nearest_free_cell(goal, passable, self.map.config.goal_search_radius)
            if goal is None:
                return None
        cells = self._search(start, passable, goal=goal)
        return None if cells is None else self.map.cells_to_world(cells)

    def plan_to_frontier(self, start_xy, blacklist=()):
        """Path to the nearest reachable frontier, or None when none is left."""
        start = self.map.world_to_cell(*start_xy)
        if not self.map.in_bounds(*start):
            return None
        frontier = self.map.frontier_mask()
        r = self.map.config.frontier_blacklist_radius
        for bx, by in blacklist:
            cx, cy = self.map.world_to_cell(bx, by)
            rc = int(math.ceil(r / self.map.resolution))
            yy, xx = np.ogrid[-rc:rc + 1, -rc:rc + 1]
            disk = xx ** 2 + yy ** 2 <= rc * rc
            y0, x0 = cy - rc, cx - rc
            ys = slice(max(y0, 0), min(cy + rc + 1, self.map.height))
            xs = slice(max(x0, 0), min(cx + rc + 1, self.map.width))
            frontier[ys, xs] &= ~disk[ys.start - y0:ys.stop - y0, xs.start - x0:xs.stop - x0]
        if not frontier.any():
            return None
        # Only drive through explored space on the way to a frontier.
        passable = self._start_passable(start) & ~self.map.unknown
        passable[start[1], start[0]] = True
        cells = self._search(start, passable, goal_mask=frontier)
        return None if cells is None else self.map.cells_to_world(cells)
