#!/usr/bin/env python3
"""3D person detector for SORT + MPC.

  color image  -> YOLOv8 person boxes -> RTMPose 17 keypoints per box
  aligned depth -> median depth under the shoulder/hip keypoints -> 3D point (camera optical frame)
  tf2          -> point in base_link -> /pedestrian_detections (PoseArray) -> sort_tracker

Drop-in replacement for perception_node.py: same output topic and message type.
"""
import os
import time

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseArray
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from person_geometry import (COCO_SKELETON, depth_to_meters, locate_person,
                             quaternion_to_matrix, transform_points)

RTMPOSE_CONFIG = 'body_2d_keypoint/rtmpose/coco/rtmpose-s_8xb256-420e_coco-256x192.py'
RTMPOSE_CHECKPOINT = ('https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/'
                      'rtmpose-s_simcc-body7_pt-body7_420e-256x192-acd4a1ef_20230504.pth')
RTMPOSE_ONNX = ('https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/'
                'rtmpose-s_simcc-body7_pt-body7_420e-256x192-acd4a1ef_20230504.zip')


def resolve_device(requested):
    """'auto' -> 'cuda:0' when PyTorch can see an NVIDIA GPU, otherwise 'cpu'."""
    if requested != 'auto':
        return requested
    try:
        import torch
        return 'cuda:0' if torch.cuda.is_available() else 'cpu'
    except ImportError:
        return 'cpu'


class YoloPersonDetector:
    """Person boxes from Ultralytics YOLO (a .pt file, or a TensorRT .engine on the Jetson)."""

    def __init__(self, model_path, device, imgsz, conf):
        from ultralytics import YOLO
        self.model = YOLO(model_path)
        self.device, self.imgsz, self.conf = device, imgsz, conf

    def __call__(self, bgr):
        result = self.model(bgr, classes=[0], conf=self.conf, imgsz=self.imgsz,
                            device=self.device, verbose=False)[0]
        return result.boxes.xyxy.cpu().numpy(), result.boxes.conf.cpu().numpy()


class MMPoseEstimator:
    """RTMPose through MMPose: the same init_model / inference_topdown calls as
    pioneer_humanoid's pose_estimation_node, but given one box per person."""

    def __init__(self, config, checkpoint, device):
        import mmpose
        from mmpose.apis import inference_topdown, init_model
        if not os.path.isabs(config):
            config = os.path.join(os.path.dirname(mmpose.__file__), '.mim', 'configs', config)
        self.model = init_model(config, checkpoint, device=device)
        self.inference_topdown = inference_topdown

    def __call__(self, bgr, boxes):
        results = self.inference_topdown(self.model, bgr, bboxes=boxes, bbox_format='xyxy')
        keypoints = np.stack([r.pred_instances.keypoints[0] for r in results])
        scores = np.stack([r.pred_instances.keypoint_scores[0] for r in results])
        return keypoints, scores


class RTMLibEstimator:
    """RTMPose as ONNX through rtmlib: no mmcv/torch needed, easier to install on a Jetson."""

    def __init__(self, onnx_model, device):
        import onnxruntime
        from rtmlib import RTMPose
        # onnxruntime only has the CUDA provider in the onnxruntime-gpu build
        use_cuda = device.startswith('cuda') and \
            'CUDAExecutionProvider' in onnxruntime.get_available_providers()
        self.device = 'cuda' if use_cuda else 'cpu'
        self.model = RTMPose(onnx_model, model_input_size=(192, 256), backend='onnxruntime',
                             device=self.device)

    def __call__(self, bgr, boxes):
        keypoints, scores = self.model(bgr, bboxes=[list(b) for b in boxes])
        return np.asarray(keypoints), np.asarray(scores)


class PersonTracker3D(Node):
    def __init__(self):
        super().__init__('person_tracker_3d')

        # Topics and frames
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('target_frame', 'base_link')
        # Models
        self.declare_parameter('device', 'auto')  # 'auto' (GPU if available), 'cpu' or 'cuda:0'
        self.declare_parameter('detector_model', 'yolov8n.pt')
        self.declare_parameter('detector_conf', 0.5)
        self.declare_parameter('detector_imgsz', 640)
        self.declare_parameter('pose_backend', 'mmpose')  # 'mmpose' or 'rtmlib'
        self.declare_parameter('pose_config', RTMPOSE_CONFIG)
        self.declare_parameter('pose_checkpoint', RTMPOSE_CHECKPOINT)
        self.declare_parameter('rtmlib_model', RTMPOSE_ONNX)
        # Depth lookup
        self.declare_parameter('keypoint_score_thr', 0.3)
        self.declare_parameter('depth_patch_radius', 3)  # px, window is (2r+1)^2
        self.declare_parameter('min_depth', 0.3)  # m
        self.declare_parameter('max_depth', 8.0)  # m, D455 depth gets noisy past ~6 m
        self.declare_parameter('depth_scale', 0.001)  # 16UC1 depth units -> m
        self.declare_parameter('bbox_fallback', True)
        # Output
        self.declare_parameter('max_rate', 15.0)  # Hz, processes the newest frame only
        self.declare_parameter('publish_debug_image', True)

        param = lambda name: self.get_parameter(name).value
        self.target_frame = param('target_frame')
        self.score_thr = param('keypoint_score_thr')
        self.patch_radius = param('depth_patch_radius')
        self.min_depth = param('min_depth')
        self.max_depth = param('max_depth')
        self.depth_scale = param('depth_scale')
        self.bbox_fallback = param('bbox_fallback')
        self.publish_debug_image = param('publish_debug_image')

        device = resolve_device(param('device'))
        self.get_logger().info(f'Loading YOLO from {param("detector_model")} on {device}')
        self.detector = YoloPersonDetector(param('detector_model'), device,
                                           param('detector_imgsz'), param('detector_conf'))
        if param('pose_backend') == 'rtmlib':
            self.pose = RTMLibEstimator(param('rtmlib_model'), device)
            pose_device = self.pose.device
        else:
            self.pose = MMPoseEstimator(param('pose_config'), param('pose_checkpoint'), device)
            pose_device = device
        self.get_logger().info(f'Loaded RTMPose ({param("pose_backend")}) on {pose_device}')

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Camera Intrinsics filled when CameraInfo arrives
        self.intrinsics = None
        self.create_subscription(CameraInfo, param('camera_info_topic'),
                                 self.camera_info_callback, 10)

        # Color and depth paired by timestamp; only the newest pair is kept
        self.latest = None
        color_sub = message_filters.Subscriber(self, Image, param('color_topic'),
                                               qos_profile=qos_profile_sensor_data)
        depth_sub = message_filters.Subscriber(self, Image, param('depth_topic'),
                                               qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([color_sub, depth_sub],
                                                                queue_size=5, slop=0.05)
        self.sync.registerCallback(self.rgbd_callback)

        self.detections_pub = self.create_publisher(PoseArray, '/pedestrian_detections', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/person_tracker/markers', 10)
        self.debug_pub = self.create_publisher(Image, '/person_tracker/debug_image', 1)

        self.create_timer(1.0 / param('max_rate'), self.process)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.get_logger().info(
            f'Waiting for {param("color_topic")} + {param("depth_topic")}, publishing in '
            f'{self.target_frame}')

    def on_parameters(self, params):
        """Apply live settings (ros2 param set / Foxglove); startup-only ones are refused."""
        live = {
            'detector_conf': (self.detector, 'conf'),
            'detector_imgsz': (self.detector, 'imgsz'),
            'keypoint_score_thr': (self, 'score_thr'),
            'depth_patch_radius': (self, 'patch_radius'),
            'min_depth': (self, 'min_depth'),
            'max_depth': (self, 'max_depth'),
            'depth_scale': (self, 'depth_scale'),
            'bbox_fallback': (self, 'bbox_fallback'),
            'publish_debug_image': (self, 'publish_debug_image'),
        }
        startup_only = [p.name for p in params if p.name not in live and p.name != 'use_sim_time']
        if startup_only:
            return SetParametersResult(
                successful=False,
                reason=f'{", ".join(startup_only)} is read at startup: change it in '
                       'config/person_tracker.yaml (or the launch arguments) and relaunch')
        for p in params:
            if p.name in live:
                obj, attr = live[p.name]
                setattr(obj, attr, p.value)
                self.get_logger().info(f'{p.name} -> {p.value}')
        return SetParametersResult(successful=True)

    def camera_info_callback(self, msg):
        self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])  # fx, fy, cx, cy

    def rgbd_callback(self, color_msg, depth_msg):
        self.latest = (color_msg, depth_msg)

    def process(self):
        if self.latest is None:
            return
        if self.intrinsics is None:
            self.get_logger().warn('No CameraInfo yet', throttle_duration_sec=2.0)
            return
        color_msg, depth_msg = self.latest
        self.latest = None
        start = time.perf_counter()

        # camera_color_optical_frame -> base_link (camera driver TF + our static mount TF)
        try:
            tf = self.tf_buffer.lookup_transform(self.target_frame, color_msg.header.frame_id,
                                                 Time())
        except TransformException as e:
            self.get_logger().warn(f'No TF {color_msg.header.frame_id} -> {self.target_frame}: {e}',
                                   throttle_duration_sec=2.0)
            return
        q, t = tf.transform.rotation, tf.transform.translation
        rotation = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        translation = np.array([t.x, t.y, t.z])

        bgr = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
        depth_m = depth_to_meters(self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough'),
                                  depth_msg.encoding, self.depth_scale)
        if depth_m.shape != bgr.shape[:2]:
            self.get_logger().error(
                f'Depth {depth_m.shape} and color {bgr.shape[:2]} differ: depth is not aligned to '
                'color. Enable align_depth on the RealSense and use aligned_depth_to_color.',
                throttle_duration_sec=5.0)
            return

        boxes, _ = self.detector(bgr)
        people = []  # (bbox, keypoints, scores, result)
        if len(boxes):
            keypoints, scores = self.pose(bgr, boxes)
            for box, kps, kp_scores in zip(boxes, keypoints, scores):
                result = locate_person(depth_m, kps, kp_scores, box, self.intrinsics,
                                       self.score_thr, self.patch_radius, self.min_depth,
                                       self.max_depth, self.bbox_fallback)
                people.append((box, kps, kp_scores, result))

        pose_array = PoseArray()
        pose_array.header.stamp = color_msg.header.stamp
        pose_array.header.frame_id = self.target_frame
        located = []
        for box, kps, kp_scores, result in people:
            if result is None:
                continue
            point, keypoints_3d, source = result
            point = transform_points(point, rotation, translation)
            keypoints_3d = transform_points(keypoints_3d, rotation, translation)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(c) for c in point)
            pose.orientation.w = 1.0
            pose_array.poses.append(pose)
            located.append((point, keypoints_3d))

        self.detections_pub.publish(pose_array)
        self.marker_pub.publish(self.make_markers(pose_array.header, located))
        if self.publish_debug_image and self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(bgr, color_msg.header, people)

        ms = (time.perf_counter() - start) * 1000
        self.get_logger().info(
            f'{len(boxes)} boxes, {len(pose_array.poses)} people located, {ms:.0f} ms/frame',
            throttle_duration_sec=2.0)

    def make_markers(self, header, located):
        """Raw (untracked) detections in base_link: torso point + 3D skeleton."""
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for i, (point, keypoints_3d) in enumerate(located):
            center = Marker()
            center.header = header
            center.ns = 'person'
            center.id = i
            center.type = Marker.SPHERE
            center.pose.position.x, center.pose.position.y, center.pose.position.z = (
                float(c) for c in point)
            center.pose.orientation.w = 1.0
            center.scale.x = center.scale.y = center.scale.z = 0.2
            center.color.r, center.color.g, center.color.b, center.color.a = 1.0, 0.3, 0.0, 1.0
            markers.markers.append(center)

            skeleton = Marker()
            skeleton.header = header
            skeleton.ns = 'skeleton'
            skeleton.id = i
            skeleton.type = Marker.LINE_LIST
            skeleton.pose.orientation.w = 1.0
            skeleton.scale.x = 0.03
            skeleton.color.r, skeleton.color.g, skeleton.color.b, skeleton.color.a = 0.0, 1.0, 1.0, 1.0
            for a, b in COCO_SKELETON:
                pa, pb = keypoints_3d[a], keypoints_3d[b]
                # Skip bones with a missing joint or a depth jump (joint landed on the background)
                if np.all(np.isfinite(pa)) and np.all(np.isfinite(pb)) and \
                        np.linalg.norm(pa - pb) < 0.8:
                    skeleton.points.append(Point(x=float(pa[0]), y=float(pa[1]), z=float(pa[2])))
                    skeleton.points.append(Point(x=float(pb[0]), y=float(pb[1]), z=float(pb[2])))
            markers.markers.append(skeleton)

        return markers

    def publish_debug(self, bgr, header, people):
        """Camera image with boxes, 2D skeletons and the distance used for each person."""
        img = bgr.copy()
        for box, kps, kp_scores, result in people:
            x1, y1, x2, y2 = box.astype(int)
            ok = result is not None
            color = (0, 200, 0) if ok else (0, 0, 255)
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            for a, b in COCO_SKELETON:
                if kp_scores[a] >= self.score_thr and kp_scores[b] >= self.score_thr:
                    cv2.line(img, tuple(kps[a].astype(int)), tuple(kps[b].astype(int)),
                             (255, 255, 0), 2)
            for (u, v), s in zip(kps, kp_scores):
                if s >= self.score_thr:
                    cv2.circle(img, (int(u), int(v)), 3, (0, 255, 255), -1)
            label = f'{result[0][2]:.2f} m ({result[2]})' if ok else 'no depth'
            cv2.putText(img, label, (x1, max(y1 - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        color, 2)
        msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        msg.header = header
        self.debug_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PersonTracker3D()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
