"""Offline tests for slam_core on a simulated maze (no ROS needed).

Run from the maze_robot folder:  python -m pytest test/test_slam_core.py
"""

import math

import numpy as np

from maze_robot.slam_core import (
    OccupancyGrid, ScanMatchingSlam, icp, se2, se2_inverse, se2_to_xyyaw, transform_points,
    wrap_angle)

# Maze walls as line segments (x1, y1, x2, y2), in metres. Outer box 4 x 3 m
# with two inner walls, so the robot drives an S-shaped corridor.
WALLS = np.array([
    [-0.5, -0.5, 3.5, -0.5], [3.5, -0.5, 3.5, 2.5], [3.5, 2.5, -0.5, 2.5], [-0.5, 2.5, -0.5, -0.5],
    [1.0, -0.5, 1.0, 1.4], [2.0, 2.5, 2.0, 0.6],
])


def simulate_scan(T_world_sensor, n_beams=720, max_range=8.0, noise=0.01, rng=None):
    """Ray-cast a 2D LiDAR against WALLS; return hits in the sensor frame."""
    x, y, yaw = se2_to_xyyaw(T_world_sensor)
    angles = yaw + np.linspace(-math.pi, math.pi, n_beams, endpoint=False)
    d = np.column_stack((np.cos(angles), np.sin(angles)))
    p = np.array([x, y])
    a, b = WALLS[:, :2], WALLS[:, 2:]
    e = b - a
    # Solve p + t*d = a + u*e for every beam/wall pair.
    denom = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
    ap = a[None, :, :] - p
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (ap[..., 0] * e[None, :, 1] - ap[..., 1] * e[None, :, 0]) / denom
        u = (ap[..., 0] * d[:, None, 1] - ap[..., 1] * d[:, None, 0]) / denom
    t = np.where((t > 0) & (u >= 0) & (u <= 1), t, np.inf)
    r = t.min(axis=1)
    keep = r <= max_range
    if rng is not None:
        r = r + rng.normal(0.0, noise, r.shape)
    hits_world = p + d[keep] * r[keep, None]
    return transform_points(se2_inverse(T_world_sensor), hits_world)


def s_path():
    """Ground-truth robot poses along the S-shaped corridor (about 4 cm apart)."""
    waypoints = [(0.25, 0.0), (0.25, 1.95), (1.5, 1.95), (1.5, 0.05), (2.75, 0.05), (2.75, 2.0)]
    poses = []
    for (x0, y0), (x1, y1) in zip(waypoints, waypoints[1:]):
        yaw = math.atan2(y1 - y0, x1 - x0)
        n = max(int(math.hypot(x1 - x0, y1 - y0) / 0.04), 1)
        if poses:  # turn on the spot first
            _, _, prev_yaw = se2_to_xyyaw(poses[-1])
            turn = wrap_angle(yaw - prev_yaw)
            for k in range(1, 9):
                poses.append(se2(x0, y0, prev_yaw + turn * k / 8))
        for k in range(n):
            s = k / n
            poses.append(se2(x0 + s * (x1 - x0), y0 + s * (y1 - y0), yaw))
    return poses


def test_icp_recovers_small_offset():
    rng = np.random.default_rng(0)
    true_pose = se2(0.25, 1.0, 0.3)
    scan = simulate_scan(true_pose, rng=rng)
    map_points = transform_points(true_pose, scan)  # perfect map from the same view
    guess = true_pose @ se2(0.08, -0.05, 0.06)
    result = icp(scan, map_points, guess)
    dx, dy, dyaw = se2_to_xyyaw(se2_inverse(true_pose) @ result.pose)
    assert math.hypot(dx, dy) < 0.01
    assert abs(dyaw) < 0.01
    assert result.fitness > 0.9


def test_grid_marks_walls_and_free_space():
    grid = OccupancyGrid(resolution=0.05, size_m=10.0)
    pose = se2(0.25, 1.0, 0.0)
    hits = transform_points(pose, simulate_scan(pose))
    grid.integrate_scan(pose[:2, 2], hits)
    values = grid.to_occupancy_values().reshape(grid.height, grid.width)

    def value_at(x, y):
        ix, iy = grid.world_to_cell(np.array([[x, y]]))[0]
        return values[iy, ix]

    # Left outer wall at x = -0.5 (hits fall on either side of the cell edge).
    assert max(value_at(-0.52, 1.0), value_at(-0.48, 1.0)) > 50
    assert value_at(0.5, 1.0) < 50       # open corridor in front of the robot
    assert value_at(0.5, 1.0) != -1
    assert value_at(-2.0, 1.0) == -1     # behind the wall: never seen


def test_slam_beats_drifting_odometry():
    rng = np.random.default_rng(1)
    truth = s_path()
    T_base_sensor = se2(-0.04, 0.0, math.pi / 2)  # LiDAR mounted rotated, like TB4

    # Odometry that slowly drifts: 3% over-reported distance and a heading bias.
    odom = [truth[0]]
    for prev, cur in zip(truth, truth[1:]):
        dx, dy, dyaw = se2_to_xyyaw(se2_inverse(prev) @ cur)
        noisy = se2(dx * 1.03, dy, dyaw * 1.03 + 0.002)
        odom.append(odom[-1] @ noisy)

    slam = ScanMatchingSlam(OccupancyGrid(resolution=0.05, size_m=12.0))
    slam_err, odom_err = [], []
    for T_true, T_odom in zip(truth, odom):
        scan = simulate_scan(T_true @ T_base_sensor, rng=rng)
        points_base = transform_points(T_base_sensor, scan)
        update = slam.process(points_base, T_base_sensor[:2, 2], T_odom)
        slam_err.append(np.linalg.norm(update.pose[:2, 2] - T_true[:2, 2]))
        odom_err.append(np.linalg.norm(T_odom[:2, 2] - T_true[:2, 2]))

    print(f'final error: odometry {odom_err[-1]:.3f} m, SLAM {slam_err[-1]:.3f} m; '
          f'max SLAM error {max(slam_err):.3f} m')
    assert odom_err[-1] > 0.25          # the drift is real
    assert slam_err[-1] < 0.06
    assert max(slam_err) < 0.06
