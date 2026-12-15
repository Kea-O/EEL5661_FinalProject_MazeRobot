"""ROS 2 node that converts LiDAR scans into a point cloud of valid hits."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

# Create a class node that gets the point cloud data from the LiDAR system on the robot and publishes it. 
# It will subscribe to the /scan topic to get the data and our publisher will build a local list of the 
# data so that we can build a map of the area. The list will have the timestamp and coordinate frame
# so that any subscribers of our publisher can see the history and current environment.
class LidarPointCloudNode(Node):
	def __init__(self):
		"""Initialize the node, register the LiDAR subscriber, and create the point-cloud publisher."""
		# Give the node a unique ROS 2 name so it can be identified and used in other functions.
		super().__init__("lidar_point_cloud")

		# Subscribe to LaserScan messages on /scan. Sensor-data QoS is used so the
		# subscription matches common LiDAR transport settings. Each received scan
		# is passed to scan_callback for conversion.
		self.subscription = self.create_subscription(
			LaserScan, "/scan", self.scan_callback, qos_profile_sensor_data
		)

		# Publish converted XYZ points as PointCloud2 messages on /scan_points.
		# The queue depth of 10 allows brief bursts of scans to be buffered.
		self.publisher = self.create_publisher(PointCloud2, "/scan_points", 10)

	def scan_callback(self, scan: LaserScan) -> None:
		"""Convert valid LiDAR range measurements into XYZ points and publish them."""
		# Build a local list of points in the LiDAR's two-dimensional coordinate
		# plane. Invalid measurements (NaN, infinity, or outside range limits) are
		# discarded so they cannot corrupt the output point cloud.
		points = []
		for index, distance in enumerate(scan.ranges):
			if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
				continue

			# Convert each polar measurement (distance, angle) into Cartesian (x, y).
			# These are planar 2-D points, so the z coordinate is always zero.
			angle = scan.angle_min + index * scan.angle_increment
			points.append(
				(distance * math.cos(angle), distance * math.sin(angle), 0.0)
			)

		# Preserve the scan's timestamp and coordinate frame in the resulting cloud,
		# then send that cloud to every subscriber of /scan_points.
		cloud = point_cloud2.create_cloud_xyz32(scan.header, points)
		self.publisher.publish(cloud)


def main(args=None) -> None:
	"""Initialize ROS 2, run the node until shutdown, and clean up resources."""
	# Initialize the ROS 2 client library and pass command-line arguments, if any.
	rclpy.init(args=args)

	# Construct the node. Its subscriptions and publishers are active immediately,
	# and rclpy.spin below keeps the node running and dispatches callbacks.
	node = LidarPointCloudNode()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		# Allow Ctrl+C to stop this executable normally.
		pass
	finally:
		# Release the node and shut down the ROS 2 client library in every exit case.
		node.destroy_node()
		rclpy.shutdown()
