"""Pure-pursuit path follower with a LiDAR safety stop. No ROS imports.

controller_node.py wraps it in a ROS 2 node.

Each control step (PurePursuit.compute):
  1. Find the path point closest to the robot, then the point `lookahead`
     metres further along the path.
  2. If that point is far to the side (a maze corner), turn on the spot.
     Otherwise drive along the arc that passes through it, slowing down on
     tight curves and near the goal.
  3. If the LiDAR sees something too close in front, stop driving forward.
  4. At the end of the path, turn to face the path's final heading.
"""

from dataclasses import dataclass
import math

import numpy as np


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class ControllerConfig:
    """Tuning parameters. Defaults are deliberately slow for a tight maze."""

    max_linear_speed: float = 0.20     # m/s
    min_linear_speed: float = 0.04     # m/s, while still driving toward the goal
    max_angular_speed: float = 1.0     # rad/s
    angular_gain: float = 2.0          # turn rate per radian of heading error
    lookahead: float = 0.30            # m
    rotate_in_place_angle: float = 0.8  # rad; turn on the spot above this error
    curvature_slowdown: float = 0.6    # higher = slower on tight curves
    goal_tolerance: float = 0.08       # m
    yaw_tolerance: float = 0.10        # rad
    slowdown_distance: float = 0.40    # m from the goal where slowing starts
    # Safety: clearance between the robot's front edge and the nearest obstacle.
    robot_radius: float = 0.18         # m
    stop_distance: float = 0.10        # m, no forward motion below this
    slow_distance: float = 0.30        # m, forward speed scaled down below this


@dataclass
class Command:
    linear: float
    angular: float
    state: str    # idle, following, turning, blocked, aligning, goal_reached


class PurePursuit:
    """Follows one path at a time; call set_path when a new plan arrives."""

    def __init__(self, config=None):
        self.config = config or ControllerConfig()
        self.path = None
        self.final_yaw = None
        self.progress = 0
        self.at_goal = False

    def set_path(self, points, final_yaw=None):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        self.path = points if len(points) else None
        self.final_yaw = final_yaw
        self.progress = 0
        self.at_goal = False

    def clear(self):
        self.set_path(np.empty((0, 2)))

    def front_clearance(self, points_base):
        """Free distance ahead of the robot's front edge, from (N, 2) LiDAR points
        in the robot frame (x forward, y left)."""
        cfg = self.config
        if points_base is None or len(points_base) == 0:
            return math.inf
        ahead = (points_base[:, 0] > 0.0) & (np.abs(points_base[:, 1]) < cfg.robot_radius + 0.02)
        if not ahead.any():
            return math.inf
        return float(points_base[ahead, 0].min() - cfg.robot_radius)

    def _lookahead_point(self, position):
        path = self.path
        # Closest point, searching only forward from the last one so the robot
        # never jumps back to an earlier part of the path.
        window = path[self.progress:self.progress + 60]
        self.progress += int(np.argmin(np.linalg.norm(window - position, axis=1)))

        remaining = self.config.lookahead
        point = path[self.progress]
        for nxt in path[self.progress + 1:]:
            seg = np.linalg.norm(nxt - point)
            if seg >= remaining:
                return point + (nxt - point) * (remaining / seg)
            remaining -= seg
            point = nxt
        return path[-1]

    def compute(self, x, y, yaw, clearance=math.inf):
        """Velocity command for a robot at (x, y, yaw) on the path's frame."""
        cfg = self.config
        if self.path is None:
            return Command(0.0, 0.0, 'idle')

        position = np.array([x, y])
        goal_distance = float(np.linalg.norm(self.path[-1] - position))
        # Hysteresis: once at the goal, stay there unless pushed well away.
        if goal_distance < cfg.goal_tolerance or (self.at_goal and goal_distance < 2 * cfg.goal_tolerance):
            self.at_goal = True
            if self.final_yaw is None:
                return Command(0.0, 0.0, 'goal_reached')
            error = wrap_angle(self.final_yaw - yaw)
            if abs(error) < cfg.yaw_tolerance:
                return Command(0.0, 0.0, 'goal_reached')
            return Command(0.0, self._turn(error), 'aligning')
        self.at_goal = False

        target = self._lookahead_point(position)
        dx, dy = target - position
        c, s = math.cos(yaw), math.sin(yaw)
        local_x, local_y = c * dx + s * dy, -s * dx + c * dy
        alpha = math.atan2(local_y, local_x)

        if abs(alpha) > cfg.rotate_in_place_angle:
            return Command(0.0, self._turn(alpha), 'turning')

        distance = max(math.hypot(local_x, local_y), 1e-6)
        curvature = 2.0 * local_y / (distance * distance)
        speed = cfg.max_linear_speed / (1.0 + cfg.curvature_slowdown * abs(curvature))
        speed = min(speed, cfg.max_linear_speed * goal_distance / cfg.slowdown_distance)
        speed = max(speed, cfg.min_linear_speed)

        state = 'following'
        if clearance < cfg.stop_distance:
            speed, state = 0.0, 'blocked'
        elif clearance < cfg.slow_distance:
            speed *= (clearance - cfg.stop_distance) / (cfg.slow_distance - cfg.stop_distance)

        angular = speed * curvature if speed > 0 else self._turn(alpha)
        angular = max(-cfg.max_angular_speed, min(cfg.max_angular_speed, angular))
        return Command(speed, angular, state)

    def _turn(self, error):
        rate = self.config.angular_gain * error
        limit = self.config.max_angular_speed
        return max(-limit, min(limit, rate))
