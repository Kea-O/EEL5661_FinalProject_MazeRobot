"""Offline closed-loop tests for planner_core and controller_core (no ROS needed).

A simulated robot drives through the same maze as test_slam_core.py. Its LiDAR
scans build the map, the planner plans on that map, and the controller drives.

Run from the maze_robot folder:  python -m pytest test/test_navigation.py -s
"""

import math

import numpy as np

from maze_robot.controller_core import ControllerConfig, PurePursuit
from maze_robot.planner_core import CostMap, Planner, PlannerConfig
from maze_robot.slam_core import OccupancyGrid, se2, transform_points

from test_slam_core import WALLS, simulate_scan

START = (0.25, 0.0, math.pi / 2)   # bottom of the first corridor, facing +y
GOAL = (2.75, 2.0)                 # top of the last corridor


def wall_distance(x, y):
    """Shortest distance from a point to any maze wall."""
    p = np.array([x, y])
    a, b = WALLS[:, :2], WALLS[:, 2:]
    ab = b - a
    t = np.clip(((p - a) * ab).sum(axis=1) / (ab * ab).sum(axis=1), 0.0, 1.0)
    return float(np.linalg.norm(a + ab * t[:, None] - p, axis=1).min())


def run(goal=None, explore=False, max_time=240.0, dt=0.1, replan_period=1.0):
    """Simulate mapping + planning + control. Returns (final pose, trace, closest wall)."""
    rng = np.random.default_rng(3)
    grid = OccupancyGrid(resolution=0.05, size_m=12.0)
    planner_cfg = PlannerConfig()
    controller = PurePursuit(ControllerConfig())
    x, y, yaw = START
    trace = [(x, y)]
    closest_wall = math.inf
    blacklist = []
    t = 0.0
    next_plan = 0.0
    last_goal_progress = (x, y, 0.0)
    reached = False

    while t < max_time:
        pose = se2(x, y, yaw)
        hits_robot = simulate_scan(pose, rng=rng)
        grid.integrate_scan((x, y), transform_points(pose, hits_robot))

        if t >= next_plan:
            next_plan = t + replan_period
            costmap = CostMap(grid.to_occupancy_values().reshape(grid.height, grid.width),
                              grid.resolution, grid.origin, planner_cfg)
            planner = Planner(costmap)
            path = None
            if goal is not None:
                gx, gy = costmap.world_to_cell(*goal)
                goal_seen = costmap.known_free[gy, gx]
                if not explore or goal_seen:
                    path = planner.plan_to_goal((x, y), goal)
            if path is None and explore:
                path = planner.plan_to_frontier((x, y), blacklist)
                # No progress toward this frontier for a while: give up on it.
                if path is not None:
                    if math.hypot(x - last_goal_progress[0], y - last_goal_progress[1]) > 0.1:
                        last_goal_progress = (x, y, t)
                    elif t - last_goal_progress[2] > 10.0:
                        blacklist.append(tuple(path[-1]))
                        last_goal_progress = (x, y, t)
            if path is None:
                controller.clear()
            else:
                d = path[-1] - path[max(len(path) - 4, 0)]
                controller.set_path(path, math.atan2(d[1], d[0]) if np.any(d) else None)

        cmd = controller.compute(x, y, yaw, controller.front_clearance(hits_robot))
        if cmd.state == 'goal_reached' and goal is not None \
                and math.hypot(x - goal[0], y - goal[1]) < 0.15:
            reached = True
            break
        if cmd.state == 'idle' and explore and goal is None:
            break  # nothing left to explore

        x += cmd.linear * math.cos(yaw) * dt
        y += cmd.linear * math.sin(yaw) * dt
        yaw += cmd.angular * dt
        trace.append((x, y))
        closest_wall = min(closest_wall, wall_distance(x, y))
        t += dt

    return (x, y, yaw), np.array(trace), closest_wall, reached, t, grid


def test_astar_path_avoids_walls():
    grid = OccupancyGrid(resolution=0.05, size_m=12.0)
    # Map the whole maze from a few viewpoints first.
    for vx, vy in [(0.25, 0.0), (0.25, 2.0), (1.5, 2.0), (1.5, 0.0), (2.75, 0.0), (2.75, 2.0)]:
        pose = se2(vx, vy, 0.0)
        grid.integrate_scan((vx, vy), transform_points(pose, simulate_scan(pose)))
    costmap = CostMap(grid.to_occupancy_values().reshape(grid.height, grid.width),
                      grid.resolution, grid.origin)
    path = Planner(costmap).plan_to_goal(START[:2], GOAL)
    assert path is not None
    assert np.linalg.norm(path[-1] - GOAL) < 0.1
    clearance = min(wall_distance(px, py) for px, py in path)
    print(f'path: {len(path)} points, closest approach to a wall {clearance:.2f} m')
    assert clearance > 0.20  # robot radius 0.18 m


def test_drive_to_known_goal():
    pose, trace, closest, reached, t, _ = run(goal=GOAL)
    print(f'known goal: reached={reached} in {t:.0f} s, closest wall {closest:.2f} m, '
          f'final ({pose[0]:.2f}, {pose[1]:.2f})')
    assert reached
    assert closest > 0.18   # never touched a wall


def test_explore_then_reach_goal():
    pose, trace, closest, reached, t, _ = run(goal=GOAL, explore=True)
    print(f'explore: reached={reached} in {t:.0f} s, closest wall {closest:.2f} m')
    assert reached
    assert closest > 0.18
