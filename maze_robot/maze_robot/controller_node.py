"""ROS 2 path-following controller: drives the robot along /plan.

Inputs
  /plan           nav_msgs/Path from planner_node (an empty path means stop)
  /scan_points    sensor_msgs/PointCloud2 from lidar_node, for the safety stop
  TF map -> base_link   robot position on the map

Output
  /cmd_vel        geometry_msgs/Twist (ROS 2 Humble). Set cmd_vel_stamped to
                  true to send TwistStamped instead (ROS 2 Jazzy).
  /controller_status   std_msgs/String

The robot stops whenever the plan, the robot pose or the LiDAR data is
missing or stale. The algorithm itself lives in controller_core.py.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from maze_robot.controller_core import ControllerConfig, PurePursuit


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller_node')

        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('cloud_topic', '/scan_points')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('cmd_vel_stamped', False)  # True on ROS 2 Jazzy
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('control_rate', 10.0)      # Hz
        self.declare_parameter('scan_timeout', 0.5)       # s
        self.declare_parameter('plan_timeout', 3.0)       # s
        self.declare_parameter('enabled', True)
        defaults = ControllerConfig()
        for name in ControllerConfig.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))

        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.map_frame = get('map_frame')
        self.base_frame = get('base_frame')
        self.stamped = bool(get('cmd_vel_stamped'))
        self.scan_timeout = float(get('scan_timeout'))
        self.plan_timeout = float(get('plan_timeout'))
        self.enabled = bool(get('enabled'))
        config = ControllerConfig(**{name: type(getattr(defaults, name))(get(name))
                                     for name in ControllerConfig.__dataclass_fields__})
        self.pursuit = PurePursuit(config)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sensor_mounts = {}

        self.create_subscription(Path, get('plan_topic'), self.plan_callback, 10)
        self.create_subscription(PointCloud2, get('cloud_topic'), self.cloud_callback,
                                 QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability))
        self.cmd_pub = self.create_publisher(
            TwistStamped if self.stamped else Twist, get('cmd_vel_topic'), 10)
        self.status_pub = self.create_publisher(String, '/controller_status', 10)
        self.create_timer(1.0 / float(get('control_rate')), self.control)

        self.points_base = None
        self.scan_time = None
        self.plan_time = None
        self.moving = False
        self.last_state = ''
        self.get_logger().info(
            f'Controller started: max {config.max_linear_speed} m/s, '
            f'publishing {"TwistStamped" if self.stamped else "Twist"} on {get("cmd_vel_topic")}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def plan_callback(self, msg):
        self.plan_time = self.now()
        if not msg.poses:
            self.pursuit.clear()
            return
        points = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        final_yaw = yaw_from_quaternion(msg.poses[-1].pose.orientation)
        self.pursuit.set_path(points, final_yaw)

    def cloud_callback(self, msg):
        frame = msg.header.frame_id
        try:
            if frame not in self.sensor_mounts:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time()).transform
                yaw = yaw_from_quaternion(t.rotation)
                c, s = math.cos(yaw), math.sin(yaw)
                self.sensor_mounts[frame] = (np.array([[c, -s], [s, c]]),
                                             np.array([t.translation.x, t.translation.y]))
        except TransformException:
            return
        R, offset = self.sensor_mounts[frame]
        points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        self.points_base = points @ R.T + offset
        self.scan_time = self.now()

    def control(self):
        state, linear, angular = self.compute()
        if state != self.last_state:
            self.get_logger().info(f'Controller: {state}')
            self.last_state = state
        self.status_pub.publish(String(data=state))

        if linear == 0.0 and angular == 0.0:
            # Send one stop command, then go quiet so teleop can still be used.
            if self.moving:
                self.publish_cmd(0.0, 0.0)
                self.moving = False
            return
        self.publish_cmd(linear, angular)
        self.moving = True

    def compute(self):
        if not self.enabled:
            return 'disabled', 0.0, 0.0
        now = self.now()
        if self.plan_time is None or now - self.plan_time > self.plan_timeout:
            return 'waiting_for_plan', 0.0, 0.0
        if self.scan_time is None or now - self.scan_time > self.scan_timeout:
            return 'waiting_for_lidar', 0.0, 0.0
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return 'waiting_for_pose', 0.0, 0.0
        x, y = t.transform.translation.x, t.transform.translation.y
        yaw = yaw_from_quaternion(t.transform.rotation)
        clearance = self.pursuit.front_clearance(self.points_base)
        cmd = self.pursuit.compute(x, y, yaw, clearance)
        return cmd.state, cmd.linear, cmd.angular

    def publish_cmd(self, linear, angular):
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.base_frame
            msg.twist.linear.x = linear
            msg.twist.angular.z = angular
        else:
            msg = Twist()
            msg.linear.x = linear
            msg.angular.z = angular
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Make sure the robot stops when the controller is shut down.
        if rclpy.ok():
            node.publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
