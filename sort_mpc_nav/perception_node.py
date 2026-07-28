import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose
import numpy as np
import cv2
from cv_bridge import CvBridge
import sys 
import torch
sys.path.insert(0, '/home/uwrt-agx-xavier')
from ultralytics import YOLO


class Perception(Node):
    def __init__(self):
        super().__init__('perception_node')
        

        # YOLOv8 TensorRT model
        self.model = YOLO('/home/uwrt-agx-xavier/yolov8n.engine')
        self.model.to('cuda')

        # CVBridge converts ROS images to numpy
        self.bridge = CvBridge()

        # Camera Intrisics filled when CameraInfo arrives
        self.fx = None
        self.fy = None
        self.cx0 = None
        self.cy0 = None

        # Latest depth fram stored for use in colour callback
        self.depth_image = None

        # Publisher
        self.detections_pub = self.create_publisher(
            PoseArray,
            '/pedestrian_detections',
            10
        )

        # Subscribers
        self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.color_callback,
            10
        )
        
        self.create_subscription(
            Image,
            '/camera/depth/image_rect_raw',
            self.depth_callback,
            10
        )

        self.create_subscription(
            CameraInfo,
            '/camera/color/camera_info',
            self.camera_info_callback,
            10
        )

    def camera_info_callback(self, msg):
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx0 = msg.k[2]
        self.cy0 = msg.k[5]

    def depth_callback(self, msg):
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def color_callback(self, msg):
        # skip if we don't have depth or camera intrinstics yet
        if self.depth_image is None or self.fx is None:
            return

        # convert ROS image to numpy BGR array for YOLOv8
        color_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # run YOLOv8
        results = self.model(color_image, verbose=False, classes=[0])

        pose_array = PoseArray()
        pose_array.header.frame_id = 'camera_color_optical_frame'
        pose_array.header.stamp = msg.header.stamp 

        for result in results:
            for box in result.boxes:
                # get bounding box center in pixels
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)

                # clamp to image bounds
                cx = max(0, min(cx, self.depth_image.shape[1] - 1))
                cy = max(0, min(cy, self.depth_image.shape[0] - 1))

                # lookup depth at bounding box center (in mm conver to meters)
                depth_mm = float(self.depth_image[cy, cx])
                if depth_mm <= 0 or depth_mm > 8000:
                    continue
                depth_m = depth_mm / 1000.0

                # back-project pixel to 3D
                X = (cx - self.cx0) * depth_m / self.fx
                Y = (cy - self.cy0) * depth_m / self.fy
                Z = depth_m

                # add to the pose array
                pose = Pose()
                pose.position.x = X
                pose.position.y = Y
                pose.position.z = Z
                pose.orientation.w = 1.0
                pose_array.poses.append(pose)

        self.detections_pub.publish(pose_array)
        self.get_logger().info(f'Detected {len(pose_array.poses)} people')

def main(args = None):
    rclpy.init(args = args)
    node = Perception()
    try: 
        rclpy.spin(node)
    except KeyboardInterrupt: 
        pass
    finally: 
        node.destroy_node()
        rclpy.shutdown()
    
if __name__ == '__main__':
    main()