import numpy as np
import pytest

from person_geometry import (deproject, depth_to_meters, locate_person, patch_depth,
                             quaternion_to_matrix, transform_points)

FX = FY = 385.0
CX, CY = 320.0, 240.0
K = (FX, FY, CX, CY)


def person_keypoints(u, v_shoulder, v_hip, half_width=20):
    """17 COCO keypoints, all confident, shoulders/hips around column u."""
    kps = np.tile([[u, (v_shoulder + v_hip) / 2]], (17, 1)).astype(float)
    kps[5], kps[6] = [u - half_width, v_shoulder], [u + half_width, v_shoulder]
    kps[11], kps[12] = [u - half_width, v_hip], [u + half_width, v_hip]
    return kps, np.ones(17)


def test_deproject_center_pixel_is_straight_ahead():
    assert np.allclose(deproject(CX, CY, 2.0, *K), [0, 0, 2.0])


def test_deproject_right_and_down_are_positive_x_y():
    x, y, z = deproject(CX + 385, CY + 385, 2.0, *K)
    assert (x, y, z) == pytest.approx((2.0, 2.0, 2.0))


def test_patch_depth_ignores_holes():
    depth = np.zeros((480, 640), np.float32)
    depth[100, 100] = 2.5  # one valid pixel among zeros (no data)
    assert patch_depth(depth, 101, 99, 3, 0.3, 8.0) == pytest.approx(2.5)
    assert np.isnan(patch_depth(np.zeros((480, 640)), 100, 100, 3, 0.3, 8.0))


def test_depth_to_meters():
    assert depth_to_meters(np.array([[1500]], np.uint16), '16UC1')[0, 0] == pytest.approx(1.5)
    assert depth_to_meters(np.array([[1.5]], np.float32), '32FC1')[0, 0] == pytest.approx(1.5)


def test_torso_median_ignores_a_shoulder_on_the_background():
    depth = np.full((480, 640), 6.0, np.float32)  # wall 6 m away
    depth[150:400, 280:360] = 2.0  # person 2 m away
    kps, scores = person_keypoints(320, 180, 300)
    kps[5] = [250, 180]  # left shoulder detected just off the body -> 6 m
    point, keypoints_3d, source = locate_person(depth, kps, scores, (270, 140, 370, 470), K)
    assert source == 'torso'
    assert point[2] == pytest.approx(2.0)
    assert keypoints_3d[5][2] == pytest.approx(6.0)


def test_bbox_fallback_when_keypoints_are_not_confident():
    depth = np.full((480, 640), 6.0, np.float32)
    depth[150:400, 280:360] = 2.0
    kps, _ = person_keypoints(320, 180, 300)
    point, _, source = locate_person(depth, kps, np.zeros(17), (270, 140, 370, 470), K)
    assert source == 'bbox'
    assert point[2] == pytest.approx(2.0)
    assert locate_person(depth, kps, np.zeros(17), (270, 140, 370, 470), K,
                         bbox_fallback=False) is None


def test_optical_frame_to_base_link():
    # RealSense camera_link -> camera_color_optical_frame rotation (roll -90, yaw -90)
    rotation = quaternion_to_matrix(-0.5, 0.5, -0.5, 0.5)
    camera_height = np.array([0.0, 0.0, 1.2])
    forward, right, down = np.eye(3)[[2, 0, 1]]  # optical Z, X, Y
    assert transform_points(forward, rotation, camera_height) == pytest.approx([1, 0, 1.2])
    assert transform_points(right, rotation, camera_height) == pytest.approx([0, -1, 1.2])
    assert transform_points(down, rotation, camera_height) == pytest.approx([0, 0, 0.2])
