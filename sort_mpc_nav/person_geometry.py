"""Geometry for the 3D person tracker: RTMPose keypoints + aligned depth -> 3D points.

Plain numpy, no ROS, so it can be unit tested on its own (see test/test_person_geometry.py).

Frames:
  optical frame (camera_color_optical_frame): X right, Y down, Z forward (out of the lens)
  base_link (REP-103):                        x forward, y left, z up
"""
import numpy as np

# COCO-17 keypoint order used by RTMPose body models
COCO_KEYPOINTS = [
    'nose', 'left_eye', 'right_eye', 'left_ear', 'right_ear',
    'left_shoulder', 'right_shoulder', 'left_elbow', 'right_elbow',
    'left_wrist', 'right_wrist', 'left_hip', 'right_hip',
    'left_knee', 'right_knee', 'left_ankle', 'right_ankle',
]

# Shoulders and hips: big, rigid, almost always on the person (unlike the bbox center)
TORSO = [5, 6, 11, 12]

COCO_SKELETON = [
    (15, 13), (13, 11), (16, 14), (14, 12), (11, 12), (5, 11), (6, 12), (5, 6),
    (5, 7), (6, 8), (7, 9), (8, 10), (0, 1), (0, 2), (1, 3), (2, 4),
]


def depth_to_meters(depth, encoding, depth_scale=0.001):
    """RealSense publishes 16UC1 in millimeters (depth_scale 0.001); some pipelines use 32FC1 meters."""
    if encoding in ('16UC1', 'mono16'):
        return depth.astype(np.float32) * depth_scale
    if encoding == '32FC1':
        return depth.astype(np.float32)
    raise ValueError(f'unsupported depth encoding {encoding}')


def patch_depth(depth_m, u, v, radius, min_depth, max_depth):
    """Median of the valid depths in a (2r+1)x(2r+1) window around pixel (u, v), nan if none.

    A window instead of one pixel because single depth pixels are often 0 (no data) or noisy.
    """
    h, w = depth_m.shape
    u, v = int(round(u)), int(round(v))
    if not (0 <= u < w and 0 <= v < h):
        return np.nan
    patch = depth_m[max(0, v - radius):v + radius + 1, max(0, u - radius):u + radius + 1]
    valid = patch[(patch > min_depth) & (patch < max_depth)]
    return float(np.median(valid)) if valid.size else np.nan


def keypoint_depths(depth_m, keypoints, scores, score_thr, radius, min_depth, max_depth):
    """Depth (m) under each keypoint; nan for low-confidence keypoints or missing depth."""
    depths = np.full(len(keypoints), np.nan)
    for j, (u, v) in enumerate(keypoints):
        if scores[j] >= score_thr:
            depths[j] = patch_depth(depth_m, u, v, radius, min_depth, max_depth)
    return depths


def deproject(u, v, depth, fx, fy, cx, cy):
    """Pinhole back-projection: pixel (u, v) at depth Z -> (X, Y, Z) in the optical frame."""
    u, v, depth = np.asarray(u, float), np.asarray(v, float), np.asarray(depth, float)
    x = (u - cx) * depth / fx
    y = (v - cy) * depth / fy
    return np.stack([x, y, depth], axis=-1)


def locate_person(depth_m, keypoints, scores, bbox, intrinsics, score_thr=0.3, radius=3,
                  min_depth=0.3, max_depth=8.0, bbox_fallback=True):
    """3D position of one person in the optical frame.

    Returns (point (3,), keypoints_3d (17, 3) with nan for unknown joints, source) or None.
    source is 'torso' when the position came from shoulder/hip keypoints, 'bbox' for the fallback.
    """
    fx, fy, cx, cy = intrinsics
    depths = keypoint_depths(depth_m, keypoints, scores, score_thr, radius, min_depth, max_depth)
    keypoints_3d = deproject(keypoints[:, 0], keypoints[:, 1], depths, fx, fy, cx, cy)

    torso = [j for j in TORSO if np.isfinite(depths[j])]
    if torso:
        # Median ignores one shoulder that is hidden behind someone else
        depth = float(np.median(depths[torso]))
        u, v = keypoints[torso].mean(axis=0)
        source = 'torso'
    elif bbox_fallback:
        # Middle of the upper body inside the box, avoiding the background around arms and legs
        x1, y1, x2, y2 = bbox
        w, h = x2 - x1, y2 - y1
        region = depth_m[int(y1 + 0.2 * h):int(y1 + 0.6 * h) + 1,
                         int(x1 + 0.35 * w):int(x2 - 0.35 * w) + 1]
        valid = region[(region > min_depth) & (region < max_depth)]
        if valid.size == 0:
            return None
        depth = float(np.median(valid))
        u, v = (x1 + x2) / 2, y1 + 0.4 * h
        source = 'bbox'
    else:
        return None

    point = deproject(u, v, depth, fx, fy, cx, cy)
    return point, keypoints_3d, source


def quaternion_to_matrix(x, y, z, w):
    """Rotation matrix from a unit quaternion (geometry_msgs order x, y, z, w)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_points(points, rotation, translation):
    """Apply p' = R p + t to an (..., 3) array of points (nan rows stay nan)."""
    return np.asarray(points) @ np.asarray(rotation).T + np.asarray(translation)
