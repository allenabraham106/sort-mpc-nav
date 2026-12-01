#!/usr/bin/env python3
"""Stand-in for the RealSense when it isn't plugged in.

Publishes a still photo of people (panned sideways so they "walk"), a flat aligned depth image
and D455-like intrinsics on the same topics the RealSense driver uses. Good for checking the
person_tracker_3d -> sort_tracker -> mpc_planner chain without hardware.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class FakeRGBD(Node):
    def __init__(self):
        super().__init__('fake_rgbd_publisher')
        self.declare_parameter('image_path', '')  # default: Ultralytics' bus.jpg
        self.declare_parameter('depth', 3.0)  # m, the whole scene is a plane this far away
        self.declare_parameter('pan_speed', 40.0)  # px/s the image slides right
        self.declare_parameter('rate', 15.0)  # Hz
        self.declare_parameter('frame_id', 'camera_color_optical_frame')

        param = lambda name: self.get_parameter(name).value
        path = param('image_path')
        if not path:
            from ultralytics.utils import ASSETS
            path = str(ASSETS / 'bus.jpg')
        image = cv2.imread(path)
        if image is None:
            raise RuntimeError(f'Could not read {path}')
        self.image = crop_resize(image, 640, 480)
        self.depth_mm = np.full((480, 640), int(param('depth') * 1000), dtype=np.uint16)
        self.pan_speed = param('pan_speed')
        self.frame_id = param('frame_id')
        self.start = self.get_clock().now()
        self.bridge = CvBridge()

        self.color_pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/aligned_depth_to_color/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 10)
        self.create_timer(1.0 / param('rate'), self.publish)
        self.get_logger().info(f'Publishing fake RGB-D from {path} at depth {param("depth")} m')

    def publish(self):
        now = self.get_clock().now()
        shift = int((now - self.start).nanoseconds * 1e-9 * self.pan_speed) % self.image.shape[1]
        stamp = now.to_msg()

        color = self.bridge.cv2_to_imgmsg(np.roll(self.image, shift, axis=1), encoding='bgr8')
        depth = self.bridge.cv2_to_imgmsg(self.depth_mm, encoding='16UC1')
        info = CameraInfo()
        info.width, info.height = 640, 480
        fx = fy = 385.0  # roughly a D455 color stream at 640x480
        info.k = [fx, 0.0, 320.0, 0.0, fy, 240.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, 320.0, 0.0, 0.0, fy, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5

        for msg in (color, depth, info):
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
        self.color_pub.publish(color)
        self.depth_pub.publish(depth)
        self.info_pub.publish(info)


def crop_resize(image, width, height):
    """Center-crop to the target aspect ratio, then resize (no stretching)."""
    h, w = image.shape[:2]
    target = width / height
    if w / h > target:
        new_w = int(h * target)
        image = image[:, (w - new_w) // 2:(w - new_w) // 2 + new_w]
    else:
        new_h = int(w / target)
        image = image[(h - new_h) // 2:(h - new_h) // 2 + new_h]
    return cv2.resize(image, (width, height))


def main(args=None):
    rclpy.init(args=args)
    node = FakeRGBD()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
