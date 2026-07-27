#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from filterpy.kalman import KalmanFilter
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import Point, PoseArray
from sort_mpc_nav.msg import TrackedPedestrian, TrackedPedestrianArray
from scipy.optimize import linear_sum_assignment
import numpy as np


MAX_MATCH_DISTANCE = 2.0 
MAX_FRAMES_MISSING = 5

class SortTracker(Node):
    def __init__(self):
        super().__init__('sort_tracker')
        self.filters = {}
        self.initialized = {}

        # One subscription for all pedestrians
        self.create_subscription(
            PoseArray,
            '/pedestrian_detections',
            self.detections_callback,
            10
        )

        # One publisher for all pedestrians
        self.tracked_pub = self.create_publisher(
            TrackedPedestrianArray,
            '/tracked_states',
            10
        )

        self.get_logger().info('SORT tracker started')

    def init_kalman_filter(self):
        kf = KalmanFilter(dim_x = 4, dim_z = 2)
        dt = 0.1 # 100ms to match our sim
    
        # Transition matrix F
        kf.F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

        # Measurement matrix H (only measures position)
        kf.H = np.array([
            [1, 0, 0, 0], 
            [0, 1, 0, 0]
        ])

        # Measurement noise (only measures position)
        kf.R = np.eye(2) * 0.5

        # Process noise (how much can the velocity change)
        kf.Q = np.eye(4) * 0.1

        # Initial State Covariance (how uncertain are we at the start)
        kf.P = np.eye(4) * 10.0

        kf.x = np.zeros((4, 1))

        return kf

    def detections_callback(self, msg):
        detections = msg.poses
        tracked_array = TrackedPedestrianArray()

        # No existing Tracks, initialize everything
        if len(self.filters) == 0:
            for i, pose in enumerate(detections):
                self.filters[i] = self.init_kalman_filter()
                self.filters[i].x = np.array([[pose.position.x], [pose.position.y], [0.0], [0.0]])
                self.initialized[i] = True
            return

        # Predict existing tracks forward
        track_ids = list(self.filters.keys())
        for tid in track_ids:
            self.filters[tid].predict()
        
        # Build cost matrix
        num_tracks = len(track_ids)
        num_dets = len(detections)

        if num_dets == 0:
            self.tracked_pub.publish(tracked_array)
            return

        cost_matrix = np.zeros((num_tracks, num_dets))
        for t, tid in enumerate(track_ids):
            pred_x = self.filters[tid].x[0, 0]
            pred_y = self.filters[tid].x[1, 0]
            for d, pose in enumberate(detections):
                dx = pred_x - pose.position.x
                dy = pred_y - pose.position.y
                cost_matrix[t, d] =  np.sqrt(dx**2 + dy**2)

        # Run Hungarian algorithm
        row_indicies, col_indices = linear_sum_assignment(cost_matrix)

        matched_tracks = set()
        matched_dets = set()

        # Update matched tracks 
        for t,d in zip(row_indices, col_indices):
            if cost_matrix[t,d] < MAX_MATCH_DISTANCE:
                tid = track_ids[t]
                measurement = np.array([[detections[d].position.x], [detections[d].position.y]])
                self.filters[tid].update(measurement)
                matched_tracks.add(t)
                matched_detes.add(d)

        # initialize unmatched detections as new tracks
        next_id = max(self.filters.keys()) + 1 if self.filters else 0
        for d, pose in enumerate(detections):
            if d not in matched_dets:
                self.filters[next_id] = self.init_kalman_filter()
                self.filters[next_id].x = np.array([[pose.position.x], [pose.position.y], [0.0], [0.0]])
                self.initialized[next_id] = True
                next_id += 1

        # Build output
        for tid in self.filters:
            tracked = TrackedPedestrians()
            tracked.id = tid
            tracked.px = self.filters[tid].x[0, 0]
            tracked.py = self.filters[tid].y[1, 0]
            tracked.vx = self.filters[tid].x[2, 0]
            tracked.vy = self.filters[tid].x[3, 0]
            tracked_array.pedestrian.append(tracked)

        self.tracked_pub.publish(tracked_array)

        

def main(args = None):
    rclpy.init(args = args)
    node = SortTracker()
    try: 
        rclpy.spin(node)
    except KeyboardInterrupt: 
        pass
    finally: 
        node.destroy_node()
        rclpy.shutdown()
    
if __name__ == '__main__':
    main()