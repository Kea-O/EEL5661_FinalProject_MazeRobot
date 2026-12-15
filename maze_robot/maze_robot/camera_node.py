# ROS 2 camera node for AprilTag detection

import cv2
import rclpy
import numpy as np
from scipy.spatial.transform import Rotation

from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_pose_stamped


class CameraNode(Node):
    # Detect the target AprilTag using the TurtleBot 4 camera

    def __init__(self):
        super().__init__('camera_node')

        # Declare configurable parameters
        self.declare_parameter(
            'image_topic', '/oakd/rgb/preview/image_raw'
        )

        self.declare_parameter('target_id', 0)

        self.declare_parameter(
            'camera_info_topic', '/oakd/rgb/preview/camera_info'
        )

        self.declare_parameter('tag_size', 0.15)
        self.declare_parameter('map_frame', 'map')

        # Retrieve parameter values
        image_topic = self.get_parameter('image_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self.target_id = self.get_parameter('target_id').value
        self.tag_size = self.get_parameter('tag_size').value
        self.map_frame = self.get_parameter('map_frame').value

        # Define the physical corners of the AprilTag in meters
        half_size = self.tag_size / 2.0

        self.object_points = np.array([
            [-half_size,  half_size, 0.0],
            [ half_size,  half_size, 0.0],
            [ half_size, -half_size, 0.0],
            [-half_size, -half_size, 0.0]
        ], dtype=np.float64)

        # Convert ROS 2 images into OpenCV images
        self.bridge = CvBridge()

        # Store camera calibration data
        self.camera_matrix = None
        self.dist_coeffs = None

        # Initialize TF2 for coordinate transformations
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        # Store the last known AprilTag pose in the map
        self.last_known_pose = None

        # Configure the AprilTag detector
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_APRILTAG_36h11
        )

        # OpenCV 4.7+ has ArucoDetector; older versions (4.5.4 on Ubuntu
        # 22.04 / ROS 2 Humble) only have the detectMarkers function.
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector_params = cv2.aruco.DetectorParameters()
            detector = cv2.aruco.ArucoDetector(
                self.dictionary,
                self.detector_params
            )
            self.detect_markers = detector.detectMarkers
        else:
            self.detector_params = cv2.aruco.DetectorParameters_create()
            self.detect_markers = lambda image: cv2.aruco.detectMarkers(
                image, self.dictionary, parameters=self.detector_params
            )

        # Subscribe to the TurtleBot 4 camera
        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        # Subscribe to camera calibration information
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        # Publish whether the target AprilTag is visible
        self.detection_pub = self.create_publisher(
            Bool,
            '/target_detected',
            10
        )

        # Publish the AprilTag pose relative to the camera
        self.pose_pub = self.create_publisher(
            PoseStamped,
            '/target_pose_camera',
            10
        )

        # Publish the AprilTag pose relative to the SLAM map
        self.map_pose_pub = self.create_publisher(
            PoseStamped,
            '/target_pose',
            10
        )

        self.target_visible = False

        self.get_logger().info(
            f'Camera node started. Listening on {image_topic}'
        )

    def camera_info_callback(self, msg):
        # Store the camera calibration information
        self.camera_matrix = np.array(
            msg.k, dtype=np.float64
        ).reshape(3, 3)

        self.dist_coeffs = np.array(
            msg.d, dtype=np.float64
        )

    def estimate_pose(self, corners):
        # Check whether camera calibration is available
        if self.camera_matrix is None or self.dist_coeffs is None:
            return None, None

        # Check whether the camera is calibrated
        if self.camera_matrix[0, 0] <= 0:
            return None, None

        # Get the four detected image corners
        image_points = np.array(
            corners, dtype=np.float64
        ).reshape(4, 2)

        # Estimate the position and orientation of the AprilTag
        success, rvec, tvec = cv2.solvePnP(
            self.object_points,
            image_points,
            self.camera_matrix,
            self.dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE
        )

        # Check whether the estimated pose is valid
        if (
            success
            and np.all(np.isfinite(rvec))
            and np.all(np.isfinite(tvec))
            and tvec[2, 0] > 0
        ):
            return rvec, tvec

        return None, None

    def transform_to_map(self, pose):
        # Transform the AprilTag pose into the SLAM map frame
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                pose.header.frame_id,
                Time.from_msg(pose.header.stamp)
            )

            map_pose = do_transform_pose_stamped(
                pose, transform
            )

            # Preserve the original observation timestamp
            map_pose.header.stamp = pose.header.stamp

            # Store the last known AprilTag position
            self.last_known_pose = map_pose

            # Publish the AprilTag pose in the SLAM map
            self.map_pose_pub.publish(map_pose)

            # Log the AprilTag position in the map
            self.get_logger().info(
                f'AprilTag map position: '
                f'X={map_pose.pose.position.x:.2f}, '
                f'Y={map_pose.pose.position.y:.2f}, '
                f'Z={map_pose.pose.position.z:.2f} m',
                throttle_duration_sec=1.0
            )

        except TransformException as error:
            self.get_logger().warning(
                f'Map transformation unavailable: {error}',
                throttle_duration_sec=5.0
            )

    def publish_pose(self, msg, rvec, tvec):
        # Convert the rotation vector into a quaternion
        quaternion = Rotation.from_rotvec(
            rvec.flatten()
        ).as_quat()

        # Create the AprilTag pose message
        pose = PoseStamped()

        # Preserve the camera timestamp and coordinate frame
        pose.header = msg.header

        # Store the AprilTag position
        pose.pose.position.x = float(tvec[0, 0])
        pose.pose.position.y = float(tvec[1, 0])
        pose.pose.position.z = float(tvec[2, 0])

        # Store the AprilTag orientation
        pose.pose.orientation.x = float(quaternion[0])
        pose.pose.orientation.y = float(quaternion[1])
        pose.pose.orientation.z = float(quaternion[2])
        pose.pose.orientation.w = float(quaternion[3])

        # Publish the AprilTag pose relative to the camera
        self.pose_pub.publish(pose)

        # Transform the AprilTag pose into the SLAM map
        self.transform_to_map(pose)

    def image_callback(self, msg):
        # Process camera images and detect the target AprilTag
        try:
            # Convert the ROS image to an OpenCV image
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )

            # Convert the image to grayscale
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # Detect AprilTags in the image
            corners, ids, rejected = self.detect_markers(gray)

            detected = False

            # Check whether the target AprilTag is visible
            if ids is not None:
                for index, tag_id in enumerate(ids.flatten()):
                    if tag_id == self.target_id:
                        detected = True

                        # Estimate the AprilTag pose
                        rvec, tvec = self.estimate_pose(
                            corners[index]
                        )

                        if rvec is not None and tvec is not None:
                            # Show the AprilTag pose
                            self.publish_pose(msg, rvec, tvec)

                            x, y, z = tvec.flatten()

                            self.get_logger().info(
                                f'AprilTag position: '
                                f'X={x:.2f}, Y={y:.2f}, Z={z:.2f} m',
                                throttle_duration_sec=1.0
                            )

                        break

            # Show the detection status
            status = Bool()
            status.data = detected
            self.detection_pub.publish(status)

            # Log the changes in target visibility
            if detected and not self.target_visible:
                self.get_logger().info(
                    f'AprilTag {self.target_id} detected!'
                )

            elif not detected and self.target_visible:
                self.get_logger().info(
                    'AprilTag no longer visible.'
                )

            self.target_visible = detected

        except Exception as error:
            self.get_logger().error(
                f'Image processing error: {error}',
                throttle_duration_sec=2.0
            )


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()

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