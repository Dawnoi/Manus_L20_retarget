from types import SimpleNamespace

import numpy as np
import pytest

from controller.manus_landmarks import (
    WUJI_21_JOINTS,
    manus_raw_nodes_to_mediapipe,
    manus_raw_nodes_to_native_manus,
    manus_raw_nodes_to_palm_frame_reference,
)


def _node(chain, joint, xyz):
    point = SimpleNamespace(x=xyz[0], y=xyz[1], z=xyz[2])
    return SimpleNamespace(
        chain_type=chain,
        joint_type=joint,
        pose=SimpleNamespace(position=point),
    )


def _complete_nodes(with_hand_root=True):
    nodes = []
    if with_hand_root:
        nodes.append(_node("Hand", "Wrist", (0.0, 0.0, 0.0)))
    for finger_index, finger in enumerate(("Thumb", "Index", "Middle", "Ring", "Pinky")):
        x = 0.02 * finger_index
        nodes.extend([
            _node(finger, "MCP", (x, 0.00, 0.00)),
            _node(finger, "PIP", (x, 0.02, 0.00)),
            _node(finger, "IP", (x, 0.04, 0.00)),
            _node(finger, "DIP", (x, 0.05, 0.00)),
            _node(finger, "TIP", (x, 0.07, 0.00)),
        ])
    return nodes


def test_semantic_mapping_ignores_raw_node_order_and_uses_dip():
    nodes = list(reversed(_complete_nodes()))
    landmarks = manus_raw_nodes_to_mediapipe(nodes, transform="identity")
    assert landmarks.shape == (21, 3)
    np.testing.assert_allclose(landmarks[0], [0.0, 0.0, 0.0])
    np.testing.assert_allclose(landmarks[7], [0.02, 0.05, 0.0])
    np.testing.assert_allclose(landmarks[8], [0.02, 0.07, 0.0])


def test_ip_mode_chooses_manus_ip_as_mediapipe_distal():
    landmarks = manus_raw_nodes_to_mediapipe(
        _complete_nodes(), transform="identity", distal_mode="ip"
    )
    np.testing.assert_allclose(landmarks[7], [0.02, 0.04, 0.0])


def test_metaglove_pro_uses_mcp_pip_dip_tip_for_long_fingers():
    landmarks = manus_raw_nodes_to_mediapipe(
        _complete_nodes(), transform="identity", layout="metaglove_pro"
    )
    # Index points preserve the selected MANUS MCP/PIP/DIP/TIP chain.
    np.testing.assert_allclose(landmarks[5], [0.02, 0.00, 0.0])
    np.testing.assert_allclose(landmarks[6], [0.02, 0.02, 0.0])
    np.testing.assert_allclose(landmarks[7], [0.02, 0.05, 0.0])
    # MANUS thumb MCP/PIP/DIP/TIP fills Wuji thumb CMC/MCP/IP/TIP slots.
    assert WUJI_21_JOINTS["Thumb"] == ("CMC", "MCP", "IP", "TIP")
    assert WUJI_21_JOINTS["Index"] == ("MCP", "PIP", "DIP", "TIP")
    np.testing.assert_allclose(landmarks[2], [0.00, 0.02, 0.0])


def test_l20_root_mcp_places_manus_mcp_at_second_long_finger_slot():
    landmarks = manus_raw_nodes_to_mediapipe(
        _complete_nodes(), transform="identity", layout="l20_root_mcp"
    )
    # The virtual root lies halfway between the hand root and MANUS MCP.
    np.testing.assert_allclose(landmarks[5], [0.01, 0.00, 0.0])
    # The second point is the actual MANUS MCP; the next two are PIP and TIP.
    np.testing.assert_allclose(landmarks[6], [0.02, 0.00, 0.0])
    np.testing.assert_allclose(landmarks[7], [0.02, 0.02, 0.0])
    np.testing.assert_allclose(landmarks[8], [0.02, 0.07, 0.0])


def test_l20_cmc_mcp_uses_manus_pip_ip_dip_tip_for_long_fingers():
    landmarks = manus_raw_nodes_to_mediapipe(
        _complete_nodes(), transform="identity", layout="l20_cmc_mcp"
    )
    # Long-finger slots map to L20 CMC/MCP/PIP/TIP. The native MANUS MCP is
    # intentionally absent from this 21-point IK input.
    np.testing.assert_allclose(landmarks[5], [0.02, 0.02, 0.0])
    np.testing.assert_allclose(landmarks[6], [0.02, 0.04, 0.0])
    np.testing.assert_allclose(landmarks[7], [0.02, 0.05, 0.0])
    np.testing.assert_allclose(landmarks[8], [0.02, 0.07, 0.0])
    # Thumb slots remain unchanged.
    np.testing.assert_allclose(landmarks[1], [0.0, 0.0, 0.0])
    np.testing.assert_allclose(landmarks[2], [0.0, 0.02, 0.0])


def test_l20_native_25_keeps_standard_21_companion_for_thumb_pipeline():
    landmarks = manus_raw_nodes_to_mediapipe(
        _complete_nodes(), transform="identity", layout="l20_native_25"
    )
    # Native five-point long-finger data is supplied through the separate
    # 25-point contract. The accompanying 21-point array remains conventional
    # so it cannot alter the calibrated thumb optimizer semantics.
    np.testing.assert_allclose(landmarks[5], [0.02, 0.00, 0.0])
    np.testing.assert_allclose(landmarks[6], [0.02, 0.02, 0.0])
    np.testing.assert_allclose(landmarks[7], [0.02, 0.05, 0.0])
    np.testing.assert_allclose(landmarks[8], [0.02, 0.07, 0.0])


def test_native_manus_view_preserves_both_ip_and_dip():
    landmarks = manus_raw_nodes_to_native_manus(_complete_nodes())
    assert landmarks.shape == (25, 3)
    # Thumb has no IP and occupies 1..4; index occupies 5..9.
    np.testing.assert_allclose(landmarks[7], [0.02, 0.04, 0.0])
    np.testing.assert_allclose(landmarks[8], [0.02, 0.05, 0.0])


def test_palm_frame_reference_uses_native_mcp_not_layout_slots():
    references = manus_raw_nodes_to_palm_frame_reference(
        _complete_nodes(), transform="identity"
    )
    assert references.shape == (3, 3)
    np.testing.assert_allclose(references[0], [0.0, 0.0, 0.0])
    np.testing.assert_allclose(references[1], [0.02, 0.0, 0.0])
    np.testing.assert_allclose(references[2], [0.04, 0.0, 0.0])


def test_missing_joint_is_rejected_instead_of_zero_filling():
    nodes = [node for node in _complete_nodes() if not (
        node.chain_type == "Ring" and node.joint_type == "DIP"
    )]
    with pytest.raises(ValueError, match="Ring joints"):
        manus_raw_nodes_to_mediapipe(nodes, transform="identity")


def test_missing_hand_root_uses_mcp_centroid():
    landmarks = manus_raw_nodes_to_mediapipe(
        _complete_nodes(with_hand_root=False), transform="identity"
    )
    np.testing.assert_allclose(landmarks[0], [0.05, 0.0, 0.0])


def test_l20_cmc_mcp_missing_hand_root_still_uses_native_mcp_centroid():
    landmarks = manus_raw_nodes_to_mediapipe(
        _complete_nodes(with_hand_root=False),
        transform="identity",
        layout="l20_cmc_mcp",
    )
    # The layout's first long-finger slots are PIP, but wrist fallback remains
    # anchored to native MCPs and therefore does not move when fingers bend.
    np.testing.assert_allclose(landmarks[0], [0.05, 0.0, 0.0])
