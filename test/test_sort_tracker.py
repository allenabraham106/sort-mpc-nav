import numpy as np
import pytest

from sort_tracker import Sort

DT = 1 / 15


def walk(start, velocity, steps):
    return [np.array(start) + np.array(velocity) * DT * k for k in range(steps)]


def test_ids_stay_with_people_and_velocity_is_estimated():
    sort = Sort(max_match_distance=1.0)
    a = walk([2.0, 1.0], [0.0, -1.0], 45)
    b = walk([3.0, -1.0], [-0.5, 0.0], 45)
    ids = None
    for k in range(45):
        # Detection order flips every frame: matching must not depend on it
        dets = [a[k], b[k]] if k % 2 else [b[k], a[k]]
        tracks = sort.step(dets, DT)
        by_pos = {t.id: t.state for t in tracks}
        assert len(tracks) == 2
        if ids is None:
            ids = sorted(by_pos)
        assert sorted(by_pos) == ids

    a_track = min(tracks, key=lambda t: np.linalg.norm(t.state[:2] - a[-1]))
    b_track = min(tracks, key=lambda t: np.linalg.norm(t.state[:2] - b[-1]))
    assert a_track.state[2:] == pytest.approx([0.0, -1.0], abs=0.1)
    assert b_track.state[2:] == pytest.approx([-0.5, 0.0], abs=0.1)


def test_track_is_deleted_after_max_frames_missing():
    sort = Sort(max_frames_missing=3)
    sort.step([[1.0, 0.0]], DT)
    for _ in range(3):
        assert len(sort.step([], DT)) == 1  # coasting on the prediction
    assert sort.step([], DT) == []


def test_min_hits_hides_one_frame_false_positives():
    sort = Sort(min_hits=3)
    assert sort.step([[1.0, 0.0]], DT) == []
    assert sort.step([[1.0, 0.0]], DT) == []
    assert len(sort.step([[1.0, 0.0]], DT)) == 1


def test_far_detection_starts_a_new_track():
    sort = Sort(max_match_distance=1.0)
    sort.step([[0.0, 0.0]], DT)
    tracks = sort.step([[5.0, 0.0]], DT)
    assert sorted(t.id for t in tracks) == [0, 1]
