"""ROS 2 SLAM node: builds a map from /scan_points and corrects the robot's pose.

Inputs
  /scan_points        sensor_msgs/PointCloud2 from lidar_node (valid LiDAR hits)
  TF odom -> base_link     wheel odometry, published by the Create 3 base
  TF base_link -> <lidar>  LiDAR mounting position, from robot_state_publisher

Outputs
  /map                nav_msgs/OccupancyGrid, republished every map_publish_period
  /slam_pose          geometry_msgs/PoseStamped, robot pose on the map per scan
  TF map -> odom      the odometry drift correction found by scan matching

The algorithm itself lives in slam_core.py; this file only moves data between
ROS and that module. Run it with:
  ros2 launch maze_robot slam.launch.py
"""

from array import array
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from maze_robot.slam_core import OccupancyGrid, ScanMatchingSlam, SlamConfig, se2, se2_to_xyyaw


def transform_msg_to_se2(transform):
    """geometry_msgs/Transform -> 3x3 2D transform (ignores z, roll and pitch)."""
    t = transform.translation
    q = transform.rotation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return se2(t.x, t.y, yaw)


def yaw_to_quaternion(yaw):
    """Return (z, w) of a quaternion rotating `yaw` radians about z."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class SlamNode(Node):
    """Wraps slam_core.ScanMatchingSlam in ROS topics and TF."""

    def __init__(self):
        super().__init__('slam_node')

        # Topics and frames
        self.declare_parameter('cloud_topic', '/scan_points')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('pose_topic', '/slam_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        # Map
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('map_size', 30.0)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('map_publish_period', 1.0)
        # TF
        self.declare_parameter('tf_publish_rate', 20.0)
        self.declare_parameter('transform_tolerance', 0.1)
        # Scan matching and map updates (see SlamConfig in slam_core.py)
        defaults = SlamConfig()
        for name in SlamConfig.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))

        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.map_frame = get('map_frame')
        self.odom_frame = get('odom_frame')
        self.base_frame = get('base_frame')
        self.max_range = float(get('max_range'))
        self.transform_tolerance = Duration(seconds=float(get('transform_tolerance')))

        config = SlamConfig(**{name: type(getattr(defaults, name))(get(name))
                               for name in SlamConfig.__dataclass_fields__})
        grid = OccupancyGrid(resolution=float(get('resolution')), size_m=float(get('map_size')))
        self.slam = ScanMatchingSlam(grid, config)

        # TF in and out
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.sensor_mounts = {}  # LiDAR frame -> T_base_sensor (it never moves)

        # Keep only the newest scan: if matching is slow, old scans are dropped.
        scan_qos = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
        self.create_subscription(PointCloud2, get('cloud_topic'), self.cloud_callback, scan_qos)

        # Latched map so RViz or a planner that starts later still gets it.
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGridMsg, get('map_topic'), map_qos)
        self.pose_pub = self.create_publisher(PoseStamped, get('pose_topic'), 10)

        self.create_timer(float(get('map_publish_period')), self.publish_map)
        self.create_timer(1.0 / float(get('tf_publish_rate')), self.publish_map_to_odom)

        self.scans = 0
        self.matched = 0
        self.get_logger().info(
            f'SLAM started: {grid.width}x{grid.height} cells at {grid.resolution} m, '
            f'listening on {get("cloud_topic")}')

    # ------------------------------------------------------------------ input

    def lookup_se2(self, target, source, stamp):
        """TF lookup at `stamp`, falling back to the latest transform."""
        try:
            return transform_msg_to_se2(self.tf_buffer.lookup_transform(
                target, source, stamp, timeout=Duration(seconds=0.05)).transform)
        except TransformException:
            return transform_msg_to_se2(self.tf_buffer.lookup_transform(
                target, source, Time()).transform)

    def cloud_callback(self, msg):
        try:
            sensor_frame = msg.header.frame_id
            if sensor_frame not in self.sensor_mounts:
                self.sensor_mounts[sensor_frame] = self.lookup_se2(
                    self.base_frame, sensor_frame, Time())
            T_base_sensor = self.sensor_mounts[sensor_frame]
            T_odom_base = self.lookup_se2(
                self.odom_frame, self.base_frame, Time.from_msg(msg.header.stamp))
        except TransformException as error:
            self.get_logger().warn(f'Waiting for TF: {error}', throttle_duration_sec=2.0)
            return

        points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        points = points[np.hypot(points[:, 0], points[:, 1]) <= self.max_range]
        if len(points) == 0:
            return

        points_base = points @ T_base_sensor[:2, :2].T + T_base_sensor[:2, 2]
        update = self.slam.process(points_base, T_base_sensor[:2, 2], T_odom_base)

        self.scans += 1
        self.matched += update.matched
        if self.scans % 50 == 0:
            self.get_logger().info(
                f'{self.scans} scans, {100.0 * self.matched / self.scans:.0f}% matched '
                f'(last fitness {update.fitness:.2f})')

        self.publish_pose(update.pose, msg.header.stamp)
        self.publish_map_to_odom()

    # ----------------------------------------------------------------- output

    def publish_pose(self, T_map_base, stamp):
        x, y, yaw = se2_to_xyyaw(T_map_base)
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.z, msg.pose.orientation.w = yaw_to_quaternion(yaw)
        self.pose_pub.publish(msg)

    def publish_map_to_odom(self):
        # Stamped slightly in the future, as slam_toolbox does, so other nodes
        # can look up map->base_link at the time of their latest odometry.
        x, y, yaw = se2_to_xyyaw(self.slam.T_map_odom)
        msg = TransformStamped()
        msg.header.stamp = (self.get_clock().now() + self.transform_tolerance).to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.odom_frame
        msg.transform.translation.x = x
        msg.transform.translation.y = y
        msg.transform.rotation.z, msg.transform.rotation.w = yaw_to_quaternion(yaw)
        self.tf_broadcaster.sendTransform(msg)

    def publish_map(self):
        grid = self.slam.grid
        msg = OccupancyGridMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = grid.resolution
        msg.info.width = grid.width
        msg.info.height = grid.height
        msg.info.origin.position.x = float(grid.origin[0])
        msg.info.origin.position.y = float(grid.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = array('b', grid.to_occupancy_values().tobytes())
        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
