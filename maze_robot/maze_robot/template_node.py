"""Template ROS 2 node for the maze robot.

Copy this file to start a new node:
  1. Copy it to maze_robot/<your_node>.py and rename the class.
  2. Add '<your_node> = maze_robot.<your_node>:main' to entry_points in setup.py.
  3. Add its parameters to config/ and a Node(...) entry to a launch file.
  4. Rebuild: colcon build --packages-select maze_robot && source install/setup.bash

This example subscribes to the LiDAR, reports the closest obstacle in front of
the robot, and publishes a status string on a timer. It never drives the robot.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# On ROS 2 Jazzy the TurtleBot 4 takes geometry_msgs/TwistStamped on /cmd_vel.
# from geometry_msgs.msg import TwistStamped


class TemplateNode(Node):
    """Minimal node showing parameters, a subscriber, a publisher and a timer."""

    def __init__(self):
        super().__init__('template_node')

        # Parameters: override in config/template_params.yaml or the launch file.
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('status_topic', '/maze_robot/status')
        self.declare_parameter('rate_hz', 2.0)
        self.declare_parameter('front_angle_deg', 30.0)

        scan_topic = self.get_parameter('scan_topic').value
        status_topic = self.get_parameter('status_topic').value
        rate_hz = self.get_parameter('rate_hz').value
        self.front_half_angle = math.radians(
            self.get_parameter('front_angle_deg').value / 2.0)

        # State updated by callbacks.
        self.front_distance = None

        # Subscribers. Sensor topics on the TurtleBot use best-effort QoS, so
        # qos_profile_sensor_data is needed or no messages will arrive.
        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, qos_profile_sensor_data)

        # Publishers.
        self.status_pub = self.create_publisher(String, status_topic, 10)

        # Timers: do periodic work here rather than inside callbacks.
        self.timer = self.create_timer(1.0 / rate_hz, self.timer_callback)

        self.get_logger().info(f'{self.get_name()} started, listening on {scan_topic}')

    def scan_callback(self, msg: LaserScan):
        """Store the closest valid range within the front sector of the scan."""
        closest = math.inf
        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))  # wrap to [-pi, pi]
            if abs(angle) <= self.front_half_angle and msg.range_min < r < msg.range_max:
                closest = min(closest, r)
        self.front_distance = closest if math.isfinite(closest) else None

    def timer_callback(self):
        """Publish a status message at a fixed rate."""
        out = String()
        if self.front_distance is None:
            out.data = 'no obstacle in front (or no scan yet)'
        else:
            out.data = f'closest obstacle in front: {self.front_distance:.2f} m'
        self.status_pub.publish(out)
        self.get_logger().debug(out.data)


def main(args=None):
    rclpy.init(args=args)
    node = TemplateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
