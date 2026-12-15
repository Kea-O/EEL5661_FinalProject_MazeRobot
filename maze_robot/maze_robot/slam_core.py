"""2D LiDAR SLAM core: ICP scan matching plus a log-odds occupancy grid.

This module has no ROS imports, so it can be tested on any machine with numpy.
slam_node.py wraps it in a ROS 2 node.

How one scan is processed (ScanMatchingSlam.process):
  1. Predict: the change in wheel odometry since the last scan gives a first
     guess of the robot's pose on the map.
  2. Correct: ICP lines the scan up with the walls already in the map. The
     correction is kept only if it is small and most points matched; otherwise
     the odometry guess is used unchanged.
  3. Update: once the robot has moved far enough, the scan is drawn into the
     occupancy grid (cells along each beam become more "free", the cell where
     the beam hit becomes more "occupied").

Poses are 3x3 homogeneous 2D transforms (numpy arrays). T_a_b maps points from
frame b into frame a, for example T_map_base maps robot points into the map.
"""

from dataclasses import dataclass
import math

import numpy as np

try:
    from scipy.spatial import cKDTree
except ImportError:  # scipy is optional; fall back to brute-force search.
    cKDTree = None


# --------------------------------------------------------------------------
# 2D transform helpers
# --------------------------------------------------------------------------

def se2(x, y, yaw):
    """Build a 3x3 transform from a position and heading (radians)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def se2_to_xyyaw(T):
    """Return (x, y, yaw) for a 3x3 transform."""
    return float(T[0, 2]), float(T[1, 2]), math.atan2(T[1, 0], T[0, 0])


def se2_inverse(T):
    """Invert a 3x3 rigid transform."""
    R = T[:2, :2]
    t = T[:2, 2]
    inv = np.eye(3)
    inv[:2, :2] = R.T
    inv[:2, 2] = -R.T @ t
    return inv


def transform_points(T, points):
    """Apply a 3x3 transform to an (N, 2) array of points."""
    return points @ T[:2, :2].T + T[:2, 2]


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def voxel_downsample(points, cell_size):
    """Keep one point per cell_size x cell_size square, to speed up ICP."""
    if len(points) == 0:
        return points
    keys = np.floor(points / cell_size).astype(np.int64)
    _, keep = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(keep)]


# --------------------------------------------------------------------------
# ICP scan matching
# --------------------------------------------------------------------------

@dataclass
class IcpResult:
    """Outcome of one ICP run."""

    pose: np.ndarray       # best transform found (same meaning as `initial`)
    fitness: float         # fraction of source points within the final match distance
    rmse: float            # RMS distance of those matched points (m)
    iterations: int
    converged: bool


class _NearestNeighbors:
    """Nearest-neighbour search over a fixed set of target points."""

    def __init__(self, target):
        self.target = target
        self.tree = cKDTree(target) if cKDTree is not None else None

    def query(self, points):
        if self.tree is not None:
            dist, idx = self.tree.query(points)
            return dist, idx
        # Brute force in chunks so memory stays small.
        dist = np.empty(len(points))
        idx = np.empty(len(points), dtype=np.int64)
        for start in range(0, len(points), 256):
            chunk = points[start:start + 256]
            d2 = ((chunk[:, None, :] - self.target[None, :, :]) ** 2).sum(axis=2)
            best = d2.argmin(axis=1)
            idx[start:start + 256] = best
            dist[start:start + 256] = np.sqrt(d2[np.arange(len(chunk)), best])
        return dist, idx


def _best_rigid_transform(src, dst):
    """Least-squares rotation + translation that moves src onto dst (Kabsch)."""
    src_mean = src.mean(axis=0)
    dst_mean = dst.mean(axis=0)
    H = (src - src_mean).T @ (dst - dst_mean)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:  # reflection, not a rotation: flip the last axis
        Vt[1, :] *= -1
        R = Vt.T @ U.T
    T = np.eye(3)
    T[:2, :2] = R
    T[:2, 2] = dst_mean - R @ src_mean
    return T


def icp(source, target, initial, max_iterations=20,
        max_correspondence=0.30, final_correspondence=0.10,
        tolerance=1e-4, min_points=20):
    """Align `source` points to `target` points with point-to-point ICP.

    source: (N, 2) points in the robot frame.
    target: (M, 2) points in the map frame.
    initial: 3x3 guess of the transform from robot frame to map frame.

    The matching distance shrinks from max_correspondence to
    final_correspondence over the iterations, so early iterations can pull in
    a poor guess and later ones ignore outliers.
    """
    pose = initial.copy()
    if len(source) < min_points or len(target) < min_points:
        return IcpResult(pose, 0.0, float('inf'), 0, False)

    nn = _NearestNeighbors(target)
    converged = False
    iteration = 0
    for iteration in range(1, max_iterations + 1):
        frac = (iteration - 1) / max(max_iterations - 1, 1)
        gate = max_correspondence + frac * (final_correspondence - max_correspondence)

        moved = transform_points(pose, source)
        dist, idx = nn.query(moved)
        mask = dist < gate
        if mask.sum() < min_points:
            break

        delta = _best_rigid_transform(moved[mask], target[idx[mask]])
        pose = delta @ pose

        dx, dy, dyaw = se2_to_xyyaw(delta)
        if math.hypot(dx, dy) < tolerance and abs(dyaw) < tolerance:
            converged = True
            break

    dist, _ = nn.query(transform_points(pose, source))
    inliers = dist < final_correspondence
    fitness = float(inliers.mean())
    rmse = float(np.sqrt((dist[inliers] ** 2).mean())) if inliers.any() else float('inf')
    return IcpResult(pose, fitness, rmse, iteration, converged)


# --------------------------------------------------------------------------
# Occupancy grid
# --------------------------------------------------------------------------

class OccupancyGrid:
    """Fixed-size log-odds occupancy grid.

    Cell (ix, iy) covers x in [origin_x + ix*res, origin_x + (ix+1)*res), and
    the same for y. Arrays are indexed [iy, ix], which is the row-major order
    nav_msgs/OccupancyGrid uses.
    """

    def __init__(self, resolution=0.05, size_m=30.0, origin=None,
                 log_odds_hit=0.85, log_odds_miss=-0.4,
                 log_odds_min=-4.0, log_odds_max=4.0, occupied_threshold=0.5):
        self.resolution = float(resolution)
        self.width = self.height = int(math.ceil(size_m / resolution))
        if origin is None:  # centre the map on (0, 0)
            origin = (-self.width * resolution / 2.0, -self.height * resolution / 2.0)
        self.origin = np.array(origin, dtype=float)

        self.log_odds_hit = log_odds_hit
        self.log_odds_miss = log_odds_miss
        self.log_odds_min = log_odds_min
        self.log_odds_max = log_odds_max
        self.occupied_threshold = occupied_threshold

        self.log_odds = np.zeros((self.height, self.width), dtype=np.float32)
        self.observed = np.zeros((self.height, self.width), dtype=bool)
        # Running sum of the exact hit positions in each cell. ICP matches
        # against their mean rather than the cell centre, which avoids a
        # half-cell bias in the pose estimate.
        self.hit_sum = np.zeros((self.height, self.width, 2), dtype=np.float64)
        self.hit_count = np.zeros((self.height, self.width), dtype=np.float64)

    @property
    def is_empty(self):
        return not self.observed.any()

    def world_to_cell(self, points):
        """Convert (N, 2) world points to integer (N, 2) cell indices (ix, iy)."""
        return np.floor((points - self.origin) / self.resolution).astype(np.int64)

    def cell_to_world(self, cells):
        """Centres of (N, 2) cells (ix, iy) in world coordinates."""
        return (cells + 0.5) * self.resolution + self.origin

    def _in_bounds(self, cells):
        return ((cells[:, 0] >= 0) & (cells[:, 0] < self.width)
                & (cells[:, 1] >= 0) & (cells[:, 1] < self.height))

    def _flat_unique(self, cells):
        cells = cells[self._in_bounds(cells)]
        return np.unique(cells[:, 1] * self.width + cells[:, 0])

    def integrate_scan(self, sensor_origin, hits):
        """Add one scan to the map.

        sensor_origin: (2,) LiDAR position in the map frame.
        hits: (N, 2) LiDAR hit points in the map frame.
        """
        if len(hits) == 0:
            return
        sensor_origin = np.asarray(sensor_origin, dtype=float)
        offsets = hits - sensor_origin
        ranges = np.linalg.norm(offsets, axis=1)
        directions = offsets / np.maximum(ranges, 1e-9)[:, None]

        # Sample every beam at half-cell steps, stopping one cell before the hit.
        step = self.resolution * 0.5
        n_samples = int(math.ceil(ranges.max() / step))
        distances = np.arange(n_samples) * step
        valid = distances[None, :] < (ranges[:, None] - self.resolution)
        samples = (sensor_origin[None, None, :]
                   + directions[:, None, :] * distances[None, :, None])
        free = self._flat_unique(self.world_to_cell(samples[valid]))
        hit_cells = self.world_to_cell(hits)
        inside = self._in_bounds(hit_cells)
        hit_flat = hit_cells[inside, 1] * self.width + hit_cells[inside, 0]
        occupied = np.unique(hit_flat)
        free = np.setdiff1d(free, occupied, assume_unique=True)

        np.add.at(self.hit_sum.reshape(-1, 2), hit_flat, hits[inside])
        np.add.at(self.hit_count.reshape(-1), hit_flat, 1.0)

        flat_lo = self.log_odds.reshape(-1)
        flat_seen = self.observed.reshape(-1)
        flat_lo[free] += self.log_odds_miss
        flat_lo[occupied] += self.log_odds_hit
        np.clip(flat_lo, self.log_odds_min, self.log_odds_max, out=flat_lo)
        flat_seen[free] = True
        flat_seen[occupied] = True

    def occupied_points(self, center=None, radius=None):
        """Mean hit position of each occupied cell, optionally only near `center`."""
        if center is None or radius is None:
            iy, ix = np.nonzero(self.log_odds > self.occupied_threshold)
        else:
            lo = self.world_to_cell(np.array([[center[0] - radius, center[1] - radius]]))[0]
            hi = self.world_to_cell(np.array([[center[0] + radius, center[1] + radius]]))[0]
            x0, y0 = max(lo[0], 0), max(lo[1], 0)
            x1, y1 = min(hi[0] + 1, self.width), min(hi[1] + 1, self.height)
            if x0 >= x1 or y0 >= y1:
                return np.empty((0, 2))
            window = self.log_odds[y0:y1, x0:x1]
            iy, ix = np.nonzero(window > self.occupied_threshold)
            ix, iy = ix + x0, iy + y0
        return self.hit_sum[iy, ix] / np.maximum(self.hit_count[iy, ix], 1.0)[:, None]

    def to_occupancy_values(self):
        """Flattened int8 values for nav_msgs/OccupancyGrid.

        -1 = never observed, otherwise occupancy probability 0-100.
        """
        prob = 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))
        values = np.rint(prob * 100.0).astype(np.int8)
        values[~self.observed] = -1
        return values.reshape(-1)


# --------------------------------------------------------------------------
# SLAM
# --------------------------------------------------------------------------

@dataclass
class SlamConfig:
    """Tuning parameters. Defaults suit a small indoor maze and an RPLIDAR."""

    # ICP
    downsample: float = 0.05            # m, voxel size applied to each scan
    match_radius: float = 8.0           # m, only map walls this close are matched
    max_iterations: int = 20
    max_correspondence: float = 0.30    # m
    final_correspondence: float = 0.10  # m
    min_points: int = 30
    # Reject a correction that is larger than this, or matches too few points.
    max_correction_xy: float = 0.20     # m per scan
    max_correction_yaw: float = 0.20    # rad per scan
    min_fitness: float = 0.5
    # Only add a scan to the map after moving this far since the last one.
    update_min_distance: float = 0.05   # m
    update_min_angle: float = 0.05      # rad


@dataclass
class SlamUpdate:
    """What happened to one scan."""

    pose: np.ndarray        # corrected T_map_base
    matched: bool           # ICP correction accepted
    integrated: bool        # scan was added to the map
    fitness: float


class ScanMatchingSlam:
    """Combines odometry, ICP and the occupancy grid. See the module docstring."""

    def __init__(self, grid, config=None):
        self.grid = grid
        self.config = config or SlamConfig()
        self.T_map_odom = np.eye(3)  # map == odom at start-up
        self.pose = np.eye(3)        # latest T_map_base
        self._last_integrated = None

    def process(self, points_base, sensor_origin_base, T_odom_base):
        """Process one scan.

        points_base: (N, 2) LiDAR hits in the robot base frame.
        sensor_origin_base: (2,) LiDAR position in the robot base frame.
        T_odom_base: 3x3 odometry pose of the robot when the scan was taken.
        """
        cfg = self.config
        predicted = self.T_map_odom @ T_odom_base
        pose = predicted
        matched = False
        fitness = 0.0

        scan = voxel_downsample(points_base, cfg.downsample)
        if not self.grid.is_empty:
            target = self.grid.occupied_points(predicted[:2, 2], cfg.match_radius)
            result = icp(scan, target, predicted,
                         max_iterations=cfg.max_iterations,
                         max_correspondence=cfg.max_correspondence,
                         final_correspondence=cfg.final_correspondence,
                         min_points=cfg.min_points)
            fitness = result.fitness
            dx, dy, dyaw = se2_to_xyyaw(se2_inverse(predicted) @ result.pose)
            if (result.fitness >= cfg.min_fitness
                    and math.hypot(dx, dy) <= cfg.max_correction_xy
                    and abs(dyaw) <= cfg.max_correction_yaw):
                pose = result.pose
                matched = True

        # Fold the correction into map->odom so odometry stays smooth.
        self.T_map_odom = pose @ se2_inverse(T_odom_base)
        self.pose = pose

        integrated = False
        if self._should_integrate(pose):
            self.grid.integrate_scan(transform_points(pose, sensor_origin_base[None, :])[0],
                                     transform_points(pose, points_base))
            self._last_integrated = pose
            integrated = True

        return SlamUpdate(pose, matched, integrated, fitness)

    def _should_integrate(self, pose):
        if self._last_integrated is None:
            return True
        dx, dy, dyaw = se2_to_xyyaw(se2_inverse(self._last_integrated) @ pose)
        return (math.hypot(dx, dy) >= self.config.update_min_distance
                or abs(dyaw) >= self.config.update_min_angle)
