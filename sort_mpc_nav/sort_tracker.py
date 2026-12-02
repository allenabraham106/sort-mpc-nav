#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Point, PoseArray
from rcl_interfaces.msg import SetParametersResult
from visualization_msgs.msg import Marker, MarkerArray
from filterpy.kalman import KalmanFilter
from sort_mpc_nav.msg import TrackedPedestrian, TrackedPedestrianArray
from scipy.optimize import linear_sum_assignment
import numpy as np


class Track:
    """One pedestrian: a constant-velocity Kalman filter over [px, py, vx, vy]."""

    def __init__(self, track_id, x, y, meas_std, accel_std):
        self.id = track_id
        self.hits = 1            # detections matched to this track so far
        self.frames_missing = 0  # consecutive frames with no matched detection
        self.accel_std = accel_std

        self.kf = KalmanFilter(dim_x=4, dim_z=2)

        # Measurement matrix H (only measures position)
        self.kf.H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ])

        # Measurement noise
        self.kf.R = np.eye(2) * meas_std ** 2

        # Initial State Covariance: position comes from the detection, velocity is unknown
        self.kf.P = np.diag([meas_std ** 2, meas_std ** 2, 4.0, 4.0])

        self.kf.x = np.array([[x], [y], [0.0], [0.0]])

    def predict(self, dt):
        # Transition matrix F for the real time between frames
        self.kf.F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

        # Process noise: people can change velocity with a random acceleration of accel_std
        G = np.array([
            [0.5 * dt ** 2, 0],
            [0, 0.5 * dt ** 2],
            [dt, 0],
            [0, dt]
        ])
        self.kf.Q = G @ G.T * self.accel_std ** 2

        self.kf.predict()

    def update(self, x, y):
        self.kf.update(np.array([[x], [y]]))
        self.hits += 1
        self.frames_missing = 0

    @property
    def state(self):
        return self.kf.x[:, 0]


class Sort:
    """SORT without ROS: predict every track, Hungarian-match detections, then update/create/delete."""

    def __init__(self, max_match_distance=2.0, max_frames_missing=5, min_hits=1,
                 meas_std=0.2, accel_std=1.0):
        self.max_match_distance = max_match_distance
        self.max_frames_missing = max_frames_missing
        self.min_hits = min_hits
        self.meas_std = meas_std
        self.accel_std = accel_std
        self.tracks = []
        self.next_id = 0

    def step(self, detections, dt):
        """detections: (N, 2) array of x, y. Returns the confirmed tracks."""
        detections = np.asarray(detections, dtype=float).reshape(-1, 2)

        # Predict existing tracks forward
        for track in self.tracks:
            track.predict(dt)

        matched_tracks = set()
        matched_dets = set()

        if self.tracks and len(detections):
            # Build cost matrix: distance from each predicted track to each detection
            predicted = np.array([track.state[:2] for track in self.tracks])
            cost_matrix = np.linalg.norm(predicted[:, None, :] - detections[None, :, :], axis=2)

            # Run Hungarian algorithm
            row_indices, col_indices = linear_sum_assignment(cost_matrix)

            # Update matched tracks
            for t, d in zip(row_indices, col_indices):
                if cost_matrix[t, d] < self.max_match_distance:
                    self.tracks[t].update(*detections[d])
                    matched_tracks.add(t)
                    matched_dets.add(d)

        for t, track in enumerate(self.tracks):
            if t not in matched_tracks:
                track.frames_missing += 1

        # Initialize unmatched detections as new tracks
        for d, (x, y) in enumerate(detections):
            if d not in matched_dets:
                self.tracks.append(Track(self.next_id, x, y, self.meas_std, self.accel_std))
                self.next_id += 1

        # Drop tracks nobody has seen for a while (people who left the frame)
        self.tracks = [t for t in self.tracks if t.frames_missing <= self.max_frames_missing]

        return [t for t in self.tracks if t.hits >= self.min_hits]


class SortTracker(Node):
    def __init__(self):
        super().__init__('sort_tracker')

        self.declare_parameter('max_match_distance', 2.0)  # m, farther than this is a new person
        self.declare_parameter('max_frames_missing', 5)    # frames a track survives without detections
        self.declare_parameter('min_hits', 1)              # detections before a track is published
        self.declare_parameter('meas_std', 0.2)            # m, detection position noise
        self.declare_parameter('accel_std', 1.0)           # m/s^2, how fast people change velocity
        self.declare_parameter('publish_markers', True)

        param = lambda name: self.get_parameter(name).value
        self.sort = Sort(
            max_match_distance=param('max_match_distance'),
            max_frames_missing=param('max_frames_missing'),
            min_hits=param('min_hits'),
            meas_std=param('meas_std'),
            accel_std=param('accel_std'),
        )
        self.publish_markers = param('publish_markers')
        self.last_stamp = None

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
        self.marker_pub = self.create_publisher(MarkerArray, '/tracked_markers', 10)

        self.add_on_set_parameters_callback(self.on_parameters)
        self.get_logger().info('SORT tracker started')

    def on_parameters(self, params):
        """Apply new settings while running (ros2 param set / Foxglove)."""
        for p in params:
            if p.name == 'publish_markers':
                self.publish_markers = p.value
            elif hasattr(self.sort, p.name):
                setattr(self.sort, p.name, p.value)
            else:
                continue
            self.get_logger().info(f'{p.name} -> {p.value}')

        # Noise settings also apply to the tracks that already exist
        for track in self.sort.tracks:
            track.kf.R = np.eye(2) * self.sort.meas_std ** 2
            track.accel_std = self.sort.accel_std
        return SetParametersResult(successful=True)

    def detections_callback(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            stamp = self.get_clock().now()

        # dt from message timestamps so the filter matches the real camera rate
        dt = 0.1
        if self.last_stamp is not None:
            dt = (stamp - self.last_stamp).nanoseconds * 1e-9
            dt = min(max(dt, 1e-3), 1.0)
        self.last_stamp = stamp

        detections = [(pose.position.x, pose.position.y) for pose in msg.poses]
        tracks = self.sort.step(detections, dt)

        # Build output
        tracked_array = TrackedPedestrianArray()
        tracked_array.header = msg.header
        for track in tracks:
            px, py, vx, vy = track.state
            tracked = TrackedPedestrian()
            tracked.id = track.id
            tracked.px = float(px)
            tracked.py = float(py)
            tracked.vx = float(vx)
            tracked.vy = float(vy)
            tracked_array.pedestrian.append(tracked)

        self.tracked_pub.publish(tracked_array)

        if self.publish_markers:
            self.marker_pub.publish(self.make_markers(tracked_array))

    def make_markers(self, tracked_array):
        """Cylinder + ID label + 1-second velocity arrow per track, for RViz."""
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for ped in tracked_array.pedestrian:
            r, g, b = track_color(ped.id)

            body = Marker()
            body.header = tracked_array.header
            body.ns = 'track'
            body.id = ped.id
            body.type = Marker.CYLINDER
            body.pose.position.x = ped.px
            body.pose.position.y = ped.py
            body.pose.position.z = 0.9
            body.pose.orientation.w = 1.0
            body.scale.x = body.scale.y = 0.5
            body.scale.z = 1.8
            body.color.r, body.color.g, body.color.b, body.color.a = r, g, b, 0.5
            markers.markers.append(body)

            label = Marker()
            label.header = tracked_array.header
            label.ns = 'track_id'
            label.id = ped.id
            label.type = Marker.TEXT_VIEW_FACING
            label.text = f'{ped.id}  {np.hypot(ped.vx, ped.vy):.1f} m/s'
            label.pose.position.x = ped.px
            label.pose.position.y = ped.py
            label.pose.position.z = 2.0
            label.pose.orientation.w = 1.0
            label.scale.z = 0.25
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            markers.markers.append(label)

            arrow = Marker()
            arrow.header = tracked_array.header
            arrow.ns = 'track_velocity'
            arrow.id = ped.id
            arrow.type = Marker.ARROW
            arrow.points = [Point(x=ped.px, y=ped.py, z=0.1),
                            Point(x=ped.px + ped.vx, y=ped.py + ped.vy, z=0.1)]
            arrow.pose.orientation.w = 1.0
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.08, 0.16, 0.16
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = r, g, b, 1.0
            markers.markers.append(arrow)

        return markers


def track_color(track_id):
    """Stable, distinct color per track ID (golden-ratio hue steps)."""
    hue = (track_id * 0.618033988749895) % 1.0
    i = int(hue * 6)
    f = hue * 6 - i
    q, t = 1.0 - f, f
    return [(1.0, t, 0.0), (q, 1.0, 0.0), (0.0, 1.0, t),
            (0.0, q, 1.0), (t, 0.0, 1.0), (1.0, 0.0, q)][i % 6]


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
