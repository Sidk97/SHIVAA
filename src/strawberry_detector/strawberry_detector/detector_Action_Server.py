import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Point, Quaternion
from cv_bridge import CvBridge
import numpy as np
import math
import cv2
import threading

from shivaa_msgs.action import TriggerDetectionAction
from shivaa_msgs.msg import IdentificationResults, Entity, StrawberryStatus
from vision_msgs.msg import BoundingBox3D
from std_msgs.msg import Header

class StrawberryDetectionActionServer(Node):
    def __init__(self):
        super().__init__('strawberry_detection_action_server')

        # Initialize buffers
        self.bridge = CvBridge()
        self.rgb_image = None
        self.depth_image = None
        self.camera_info = None

        # Init ROS Topics
        self.rgb_sub = self.create_subscription(Image, '/zed2i/zed_node/left/image_rect_color', self.rgb_callback, 10)
        self.depth_sub = self.create_subscription(Image, '/zed2i/zed_node/depth/depth_registered', self.depth_callback, 10)
        self.info_sub = self.create_subscription(CameraInfo, '/zed2i/zed_node/left/camera_info', self.info_callback, 10)

        # Init Action Server
        self._as_trigger_detection = ActionServer(
            self,
            TriggerDetectionAction,
            '/msr/Preprocessing/detection_action',
            self.execute_detection
        )

        self.lock = threading.Lock()

    def rgb_callback(self, msg):
        with self.lock:
            self.rgb_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8') #numpy array

    def depth_callback(self, msg):
        with self.lock:
            self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough') #2D array

    def info_callback(self, msg):
        with self.lock:
            self.camera_info = msg

    def have_depth_at(self, pt):
        x = int(pt[0])
        y = int(pt[1])
        if 0 <= y < self.depth_image.shape[0] and 0 <= x < self.depth_image.shape[1]:
            z = self.depth_image[y, x]
            return not math.isnan(z) and z > 0
        return False

    def convert_points_to_3d(self, points_2d):
        if self.camera_info is None:
            self.get_logger().error("Camera info not received.")
            return []

        fx = self.camera_info.k[0]
        fy = self.camera_info.k[4]
        cx = self.camera_info.k[2]
        cy = self.camera_info.k[5]

        points_3d = []
        for i, (x, y) in enumerate(points_2d):
            if self.have_depth_at((x, y)):
                z = float(self.depth_image[int(y), int(x)])
                X = (x - cx) * z / fx
                Y = (y - cy) * z / fy
                points_3d.append(Point(x=X, y=Y, z=z))
            else:
                self.get_logger().warn(f"Invalid depth for point {i} at ({x}, {y})")
                points_3d.append(Point(x=float("nan"), y=float("nan"), z=float("nan")))
        return points_3d

    def convert_to_shivaa_msg(self, points_3d, bounding_boxes):
        res = IdentificationResults()
        res.header = Header(frame_id="zed2i_left_camera_optical_frame")
        for i, p in enumerate(points_3d):
            if math.isnan(p.x) or math.isnan(p.y) or math.isnan(p.z):
                continue
            entity = Entity()
            entity.id = i
            entity.strawberry_status = StrawberryStatus(status=StrawberryStatus.RIPE)
            entity.probability = 1.0  # Hardcoded confidence

            bbox = BoundingBox3D()
            bbox.center.position = p
            bbox.center.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
            bbox.size_x = bounding_boxes[i][2] * p.z / self.camera_info.k[0]  # Approximate 3D width
            bbox.size_y = bounding_boxes[i][3] * p.z / self.camera_info.k[4]  # Approximate 3D height
            bbox.size_z = 0.1  # Assumed depth extent

            entity.bounding_box = bbox
            res.entities.append(entity)
        return res

    def wait_for_images(self):
        while rclpy.ok():
            cv2.waitKey(100)
            with self.lock:
                if self.rgb_image is not None and self.depth_image is not None and self.camera_info is not None:
                    break
            self.get_logger().info("Waiting for images and camera info...")

    def detect_ripe_strawberries(self, rgb_image):
        hsv = cv2.cvtColor(rgb_image, cv2.COLOR_BGR2HSV)

        # HSV ranges for ripe strawberries (red color)
        lower_red1 = np.array([0, 90, 85])
        upper_red1 = np.array([5, 255, 255])
        lower_red2 = np.array([165, 90, 85])
        upper_red2 = np.array([180, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)

        # Morphological opening to remove noise
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        points_2d = []
        bounding_boxes = []
        min_area = 500  # Minimum area threshold for detection

        for contour in contours:
            if cv2.contourArea(contour) > min_area:
                x, y, w, h = cv2.boundingRect(contour)
                center_x = x + w / 2.0
                center_y = y + h / 2.0
                points_2d.append((center_x, center_y))
                bounding_boxes.append((x, y, w, h))

        return points_2d, bounding_boxes

    async def execute_detection(self, goal_handle):
        self.get_logger().info("Action request received: starting strawberry detection")

        self.wait_for_images()

        with self.lock:
            rgb_copy = self.rgb_image.copy()
            depth_copy = self.depth_image.copy()

        # Perform detection
        points_2d, bounding_boxes = self.detect_ripe_strawberries(rgb_copy)

        # Publish feedback (empty, to mimic original)
        goal_handle.publish_feedback(TriggerDetectionAction.Feedback())

        # Convert to 3D
        points_3d = self.convert_points_to_3d(points_2d)

        # Build result
        res = self.convert_to_shivaa_msg(points_3d, bounding_boxes)

        self.get_logger().info(f"Detected {len(points_3d)} ripe strawberries.")

        goal_handle.succeed()
        return TriggerDetectionAction.Result(result=res)

def main(args=None):
    rclpy.init(args=args)
    node = StrawberryDetectionActionServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()