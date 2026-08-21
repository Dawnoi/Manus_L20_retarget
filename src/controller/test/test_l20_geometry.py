import numpy as np

from controller.l20_geometry import (
    L20RetargetGeometry,
)


def test_full_hand_target_rebuilds_l20_length_finger_chains():
    neutral = np.zeros((21, 3), dtype=np.float64)
    segment_lengths = np.ones((5, 4), dtype=np.float64)
    segment_directions = np.zeros((5, 4, 3), dtype=np.float64)
    segment_directions[:, :, 1] = 1.0

    # Give each L20 root a stable neutral anchor.
    for finger_index in range(5):
        neutral[1 + 4 * finger_index] = [float(finger_index), 0.0, 0.0]

    geometry = L20RetargetGeometry(
        neutral_keypoints=neutral,
        segment_lengths=segment_lengths,
        segment_directions=segment_directions,
    )

    source = np.zeros((21, 3), dtype=np.float64)
    for finger_index in range(5):
        start = 1 + 4 * finger_index
        source[start] = [float(finger_index), 0.0, 0.0]
        source[start + 1] = [float(finger_index), 2.0, 0.0]
        source[start + 2] = [float(finger_index), 2.0, 3.0]
        source[start + 3] = [float(finger_index), 5.0, 3.0]

    target = geometry.full_hand_target_keypoints(source)

    for finger_index in range(5):
        start = 1 + 4 * finger_index
        np.testing.assert_allclose(target[start], neutral[start])
        np.testing.assert_allclose(target[start + 1], neutral[start] + [0.0, 1.0, 0.0])
        np.testing.assert_allclose(target[start + 2], neutral[start] + [0.0, 1.0, 1.0])
        np.testing.assert_allclose(target[start + 3], neutral[start] + [0.0, 2.0, 1.0])


def test_full_hand_target_uses_neutral_fallback_for_degenerate_segment():
    neutral = np.zeros((21, 3), dtype=np.float64)
    neutral[5] = [2.0, 0.0, 0.0]
    segment_lengths = np.ones((5, 4), dtype=np.float64)
    segment_directions = np.zeros((5, 4, 3), dtype=np.float64)
    segment_directions[:, :, 2] = 1.0
    geometry = L20RetargetGeometry(
        neutral_keypoints=neutral,
        segment_lengths=segment_lengths,
        segment_directions=segment_directions,
    )

    source = np.zeros((21, 3), dtype=np.float64)
    source[5] = [10.0, 0.0, 0.0]
    source[6] = source[5]
    source[7] = [10.0, 0.0, 2.0]
    source[8] = [10.0, 0.0, 4.0]

    target = geometry.full_hand_target_keypoints(source)

    np.testing.assert_allclose(target[5], neutral[5])
    np.testing.assert_allclose(target[6], neutral[5] + [0.0, 0.0, 1.0])
