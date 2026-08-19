"""MediaPipe format conversion utilities for hand pose data."""

import numpy as np


class MediaPipeSmoother:
    """Maintains independent MediaPipe format data smoothing buffer for each hand."""
    def __init__(self, buffer_size=5):
        self.buffer_size = buffer_size
        self.mediapipe_pose_buffer = None
    
    def smooth(self, mediapipe_pose):
        """Apply multi-frame smoothing to MediaPipe format pose data."""
        if self.mediapipe_pose_buffer is None:
            self.mediapipe_pose_buffer = [mediapipe_pose.copy() for _ in range(self.buffer_size)]
            return mediapipe_pose

        self.mediapipe_pose_buffer.append(mediapipe_pose.copy())

        if len(self.mediapipe_pose_buffer) > self.buffer_size:
            self.mediapipe_pose_buffer.pop(0)

        n = len(self.mediapipe_pose_buffer)
        if n == 1:
            weights = np.array([1.0])
        else:
            weights = np.exp(np.linspace(-2.0, 0.0, n))
            weights = weights / np.sum(weights)

        smoothed_pose = np.zeros_like(mediapipe_pose)
        for frame, weight in zip(self.mediapipe_pose_buffer, weights):
            smoothed_pose += weight * frame

        return smoothed_pose


# Coordinate transformation matrices for MANO hand model
OPERATOR2MANO_RIGHT = np.array([
    [0, 0, -1],
    [-1, 0, 0],
    [0, 1, 0],
])

OPERATOR2MANO_LEFT = np.array([
    [0, 0, -1],
    [1, 0, 0],
    [0, -1, 0],
])


def estimate_frame_from_hand_points(keypoint_3d_array: np.ndarray) -> np.ndarray:
    """
    Compute the 3D coordinate frame (orientation only) from detected 3d key points.
    
    Args:
        keypoint_3d_array: keypoint3 detected from hand detector. Shape: (21, 3)
        
    Returns:
        frame: the coordinate frame of wrist in MANO convention
    """
    values = np.asarray(keypoint_3d_array, dtype=np.float64)
    if values.shape == (21, 3):
        # Standard MediaPipe input: wrist, index MCP, middle MCP.
        points = values[[0, 5, 9], :]
    elif values.shape == (25, 3):
        # Native MANUS/L20 input preserves the same joints at 0/5/10.
        points = values[[0, 5, 10], :]
    elif values.shape == (3, 3):
        # Explicit palm-frame references: wrist, index MCP, middle MCP.
        # This form is used by the MANUS adapter when the four-finger IK
        # layout repurposes slots 5/9 for PIP/IP.
        points = values
    else:
        raise ValueError(
            "hand frame estimation expects (21, 3) landmarks or explicit "
            f"(3, 3) palm references, got {values.shape}"
        )

    x_vector = points[0] - points[2]

    points = points - np.mean(points, axis=0, keepdims=True)
    u, s, v = np.linalg.svd(points)

    normal = v[2, :]

    x = x_vector - np.sum(x_vector * normal) * normal
    x = x / np.linalg.norm(x)
    z = np.cross(x, normal)

    if np.sum(z * (points[1] - points[2])) < 0:
        normal *= -1
        z *= -1
    frame = np.stack([x, normal, z], axis=1)
    return frame


def apply_mediapipe_transformations(
    keypoint_3d_array: np.ndarray,
    hand_type: str = "right",
    frame_keypoints: np.ndarray | None = None,
) -> np.ndarray:
    """
    Apply the same coordinate transformations as MediaPipe data processing.
    
    Args:
        keypoint_3d_array: numpy array of shape (21, 3) or the native
            MANUS/L20 shape (25, 3). Both layouts put wrist, index MCP, and
            middle MCP at indices 0, 5, and 10 respectively.
        hand_type: "right" or "left" - determines coordinate system
        
    Returns:
        transformed_joint_pos: numpy array of shape (21, 3) - transformed landmarks
    """
    hand_type = hand_type.lower()
    
    keypoint_3d_array = np.asarray(keypoint_3d_array, dtype=np.float64)
    if keypoint_3d_array.shape not in ((21, 3), (25, 3)):
        raise ValueError(
            "expected keypoint_3d_array with shape (21, 3) or (25, 3), "
            f"got {keypoint_3d_array.shape}"
        )
    keypoint_3d_array = keypoint_3d_array - keypoint_3d_array[0:1, :]

    if frame_keypoints is None:
        frame_values = keypoint_3d_array
    else:
        frame_values = np.asarray(frame_keypoints, dtype=np.float64)
        if frame_values.shape != (3, 3):
            raise ValueError(
                f"frame_keypoints must have shape (3, 3), got {frame_values.shape}"
            )
        # Frame references are expressed in the same raw MANUS frame as the
        # input landmarks. Translate them to the input wrist before estimating
        # orientation; this keeps the result invariant to the selected IK
        # landmark layout.
        frame_values = frame_values - keypoint_3d_array[0:1, :]

    mediapipe_wrist_rot = estimate_frame_from_hand_points(frame_values)
    
    operator2mano = OPERATOR2MANO_RIGHT if hand_type == "right" else OPERATOR2MANO_LEFT
    joint_pos = keypoint_3d_array @ mediapipe_wrist_rot @ operator2mano
    
    return joint_pos


__all__ = [
    'MediaPipeSmoother',
    'OPERATOR2MANO_RIGHT',
    'OPERATOR2MANO_LEFT',
    'estimate_frame_from_hand_points',
    'apply_mediapipe_transformations',
]
