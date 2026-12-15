"""ROS 2 path planner: plans a route on the SLAM map and publishes it as /plan.

Inputs
  /map            nav_msgs/OccupancyGrid from slam_node (or slam_toolbox)
  /target_pose    geometry_msgs/PoseStamped, AprilTag position in the map (camera_node)
  /goal_pose      geometry_msgs/PoseStamped, a goal clicked in RViz ("2D Goal Pose")
  TF map -> base_link   robot position on the map

Outputs
  /plan             nav_msgs/Path for controller_node (empty = stop)
  /planner_status   std_msgs/String: what the planner is doing

Goal priority, re-planned every plan_period seconds:
  1. The AprilTag: drive to a point `standoff` metres in front of it, facing it.
  2. A goal clicked in RViz.
  3. If `explore` is true: the nearest unexplored frontier.
The algorithm itself lives in planner_core.py.
"""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from maze_robot.planner_core import CostMap, Planner, PlannerConfig


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PlannerNode(Node):

    def __init__(self):
        super().__init__('planner_node')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('target_topic', '/target_pose')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('plan_period', 1.0)       # s between re-plans
        self.declare_parameter('explore', True)          # search for the tag
        self.declare_parameter('standoff', 0.35)         # m, stop this far from the tag
        self.declare_parameter('goal_reached_distance', 0.12)  # m
        self.declare_parameter('tag_smoothing', 0.3)     # 0-1, weight of each new tag sighting
        self.declare_parameter('stuck_timeout', 15.0)    # s without progress -> skip frontier
        defaults = PlannerConfig()
        for name in PlannerConfig.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))

        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.map_frame = get('map_frame')
        self.base_frame = get('base_frame')
        self.explore = bool(get('explore'))
        self.standoff = float(get('standoff'))
        self.goal_reached_distance = float(get('goal_reached_distance'))
        self.tag_smoothing = float(get('tag_smoothing'))
        self.stuck_timeout = float(get('stuck_timeout'))
        self.config = PlannerConfig(**{name: type(getattr(defaults, name))(get(name))
                                       for name in PlannerConfig.__dataclass_fields__})

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, get('map_topic'), self.map_callback, map_qos)
        self.create_subscription(PoseStamped, get('target_topic'), self.target_callback, 10)
        self.create_subscription(PoseStamped, get('goal_topic'), self.goal_callback, 10)
        self.plan_pub = self.create_publisher(Path, get('plan_topic'), 10)
        self.status_pub = self.create_publisher(String, '/planner_status', 10)
        self.create_timer(float(get('plan_period')), self.plan)

        self.costmap = None
        self.map_changed = False
        self.map_msg = None
        self.tag = None            # smoothed tag position (x, y) on the map
        self.manual_goal = None    # (x, y, yaw) from RViz
        self.done = False
        self.blacklist = []
        self.progress_pose = None  # (x, y, time) of the last real progress
        self.last_status = ''

        self.get_logger().info(
            f'Planner started (explore={self.explore}). Waiting for {get("map_topic")}.')

    # ----------------------------------------------------------------- inputs

    def map_callback(self, msg):
        self.map_msg = msg
        self.map_changed = True

    def target_callback(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            self.get_logger().warn(
                f'Ignoring tag pose in frame {msg.header.frame_id}; expected {self.map_frame}',
                throttle_duration_sec=5.0)
            return
        new = np.array([msg.pose.position.x, msg.pose.position.y])
        if self.tag is None:
            self.get_logger().info(f'Target tag found at ({new[0]:.2f}, {new[1]:.2f}).')
            self.tag = new
            self.done = False  # a goal reached earlier does not count for the tag
        else:
            self.tag = (1.0 - self.tag_smoothing) * self.tag + self.tag_smoothing * new

    def goal_callback(self, msg):
        yaw = yaw_from_quaternion(msg.pose.orientation)
        self.manual_goal = (msg.pose.position.x, msg.pose.position.y, yaw)
        self.done = False
        self.get_logger().info(f'New goal ({self.manual_goal[0]:.2f}, {self.manual_goal[1]:.2f}).')

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time(),
                                                timeout=Duration(seconds=0.1))
        except TransformException as error:
            self.get_logger().warn(f'No robot pose yet: {error}', throttle_duration_sec=5.0)
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_from_quaternion(t.transform.rotation))

    # --------------------------------------------------------------- planning

    def set_status(self, text):
        if text != self.last_status:
            self.get_logger().info(f'Planner: {text}')
            self.last_status = text
        self.status_pub.publish(String(data=text))

    def plan(self):
        if self.map_msg is None:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        x, y, _ = pose

        if self.map_changed:
            m = self.map_msg
            values = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
            self.costmap = CostMap(values, m.info.resolution,
                                   (m.info.origin.position.x, m.info.origin.position.y),
                                   self.config)
            self.map_changed = False
        planner = Planner(self.costmap)

        # Choose the goal.
        goal = None
        if self.tag is not None:
            # Stop `standoff` metres short of the tag, on the robot's side of it.
            direction = self.tag - np.array([x, y])
            distance = float(np.linalg.norm(direction))
            heading = math.atan2(direction[1], direction[0])
            if distance > 1e-3:
                stop = self.tag - direction / distance * self.standoff
                goal = (float(stop[0]), float(stop[1]), heading, 'tag')
        elif self.manual_goal is not None:
            goal = (*self.manual_goal, 'goal')

        if goal is not None:
            gx, gy, gyaw, source = goal
            close = math.hypot(gx - x, gy - y) < self.goal_reached_distance
            if source == 'tag' and math.hypot(*(self.tag - np.array([x, y]))) <= self.standoff + 0.05:
                close = True
            if close or self.done:
                self.done = True
                self.publish_path(None)
                self.set_status('TARGET_REACHED' if source == 'tag' else 'GOAL_REACHED')
                return
            path = planner.plan_to_goal((x, y), (gx, gy))
            if path is None:
                self.publish_path(None)
                self.set_status(f'NO_PATH_TO_{source.upper()}')
                return
            self.publish_path(path, gyaw)
            self.set_status('APPROACHING_TARGET' if source == 'tag' else 'GOING_TO_GOAL')
            return

        if not self.explore:
            self.publish_path(None)
            self.set_status('IDLE')
            return

        path = planner.plan_to_frontier((x, y), self.blacklist)
        if path is None:
            self.publish_path(None)
            self.set_status('EXPLORATION_COMPLETE')
            return
        self.check_progress(x, y, path[-1])
        self.publish_path(path, None)
        self.set_status('EXPLORING')

    def check_progress(self, x, y, frontier):
        """Give up on a frontier if the robot has not moved for stuck_timeout."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.progress_pose is None or math.hypot(x - self.progress_pose[0],
                                                    y - self.progress_pose[1]) > 0.10:
            self.progress_pose = (x, y, now)
        elif now - self.progress_pose[2] > self.stuck_timeout:
            self.get_logger().warn(
                f'No progress toward frontier ({frontier[0]:.2f}, {frontier[1]:.2f}); skipping it.')
            self.blacklist.append((float(frontier[0]), float(frontier[1])))
            self.progress_pose = (x, y, now)

    def publish_path(self, points, final_yaw=None):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        if points is not None and len(points):
            n = len(points)
            for i, (px, py) in enumerate(points):
                if i == n - 1 and final_yaw is not None:
                    yaw = final_yaw
                else:
                    a, b = points[max(i - 1, 0)], points[min(i + 1, n - 1)]
                    yaw = math.atan2(b[1] - a[1], b[0] - a[0]) if n > 1 else 0.0
                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x = float(px)
                pose.pose.position.y = float(py)
                pose.pose.orientation.z = math.sin(yaw / 2.0)
                pose.pose.orientation.w = math.cos(yaw / 2.0)
                msg.poses.append(pose)
        self.plan_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
