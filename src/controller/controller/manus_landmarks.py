"""Strict MANUS raw-skeleton to MediaPipe-landmark conversion.

MANUS raw node ids are not a stable skeleton contract.  The ROS message also
publishes semantic ``chain_type`` and ``joint_type`` fields, so this module
uses those fields and produces the 21 points expected by ``wuji_retargeting``.
It has no ROS dependency and is deliberately suitable for recorded-bag tests.
"""
from __future__ import annotations

from typing import Iterable

import numpy as np


FINGER_CHAINS = ("Thumb", "Index", "Middle", "Ring", "Pinky")
FINGER_SLOTS = {
    "Thumb": (1, 2, 3, 4),
    "Index": (5, 6, 7, 8),
    "Middle": (9, 10, 11, 12),
    "Ring": (13, 14, 15, 16),
    "Pinky": (17, 18, 19, 20),
}

# L20's engineering four-point chain has a fixed root anchor before the
# independently controlled MCP. MANUS does not publish a separate CMC point
# for long fingers, so the first point is synthesized on the wrist->MCP
# segment. The second point remains the actual MANUS metacarpal/MCP node.
L20_ROOT_FRACTION = 0.5

# Wuji follows MediaPipe's 21-landmark anatomy.  The thumb is intentionally
# different from the long fingers: its four slots are CMC/MCP/IP/TIP, while
# long-finger slots are MCP/PIP/DIP/TIP.  MANUS names the four thumb nodes
# MCP/PIP/DIP/TIP; they are assigned in order to those Wuji thumb slots.
WUJI_21_JOINTS = {
    "Thumb": ("CMC", "MCP", "IP", "TIP"),
    "Index": ("MCP", "PIP", "DIP", "TIP"),
    "Middle": ("MCP", "PIP", "DIP", "TIP"),
    "Ring": ("MCP", "PIP", "DIP", "TIP"),
    "Pinky": ("MCP", "PIP", "DIP", "TIP"),
}

# MANUS-native display contract: wrist followed by every reported joint on
# each finger. Unlike Wuji's 21-point input, long fingers preserve IP and DIP
# separately. MANUS does not publish an IP node for the thumb.
NATIVE_MANUS_JOINTS = {
    "Thumb": ("MCP", "PIP", "DIP", "TIP"),
    "Index": ("MCP", "PIP", "IP", "DIP", "TIP"),
    "Middle": ("MCP", "PIP", "IP", "DIP", "TIP"),
    "Ring": ("MCP", "PIP", "IP", "DIP", "TIP"),
    "Pinky": ("MCP", "PIP", "IP", "DIP", "TIP"),
}
NATIVE_MANUS_SLOTS = {}
_native_offset = 1
for _native_chain in FINGER_CHAINS:
    _native_count = len(NATIVE_MANUS_JOINTS[_native_chain])
    NATIVE_MANUS_SLOTS[_native_chain] = tuple(
        range(_native_offset, _native_offset + _native_count)
    )
    _native_offset += _native_count

# MetaGlove Pro exposes an extra IP node on the four long fingers.  Wuji's
# The selected MANUS-to-L20 convention keeps the long-finger DIP point:
# MCP/PIP/DIP/TIP. The thumb's MANUS MCP/PIP/DIP/TIP sequence fills
# Wuji's CMC/MCP/IP/TIP slots by order.
METAGLOVE_PRO_JOINTS = {
    "Thumb": ("MCP", "PIP", "DIP", "TIP"),
    "Index": ("MCP", "PIP", "DIP", "TIP"),
    "Middle": ("MCP", "PIP", "DIP", "TIP"),
    "Ring": ("MCP", "PIP", "DIP", "TIP"),
    "Pinky": ("MCP", "PIP", "DIP", "TIP"),
}

# This is the coordinate convention previously used by wujihand_node.py.
# Keep it as the default so migration changes the point ordering/validation,
# not the established MANUS-to-Wuji orientation.  The Retargeter subsequently
# estimates a palm frame and applies side-specific transformation itself.
TRANSFORMS = {
    "identity": np.eye(3, dtype=np.float64),
    "manus_legacy_wuji": np.diag([1.0, -1.0, 1.0]),
    "manus_y_up_to_rh": np.array(
        [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],
        dtype=np.float64,
    ),
}

_CHAIN_ALIASES = {chain.lower(): chain for chain in FINGER_CHAINS}
_CHAIN_ALIASES["hand"] = "Hand"
_JOINT_ALIASES = {joint.lower(): joint for joint in ("MCP", "PIP", "IP", "DIP", "TIP")}


def manus_raw_nodes_to_mediapipe(
    raw_nodes: Iterable[object],
    *,
    transform: str = "manus_legacy_wuji",
    distal_mode: str = "dip",
    layout: str = "landmark",
) -> np.ndarray:
    """Convert a complete MANUS hand skeleton to ``(21, 3)`` meters.

    Point order is MediaPipe wrist, then thumb/index/middle/ring/pinky with
    four points each. The thumb slots are ``CMC, MCP, IP, TIP``; the standard
    long-finger slots are ``MCP, PIP, DIP, TIP``. ``metaglove_pro`` maps
    MANUS's ``MCP, PIP, DIP, TIP`` nodes into those slots. ``l20_root_mcp``
    instead emits ``root, MCP, PIP, TIP`` for long fingers, where ``root`` is
    a virtual point between the wrist and the real MANUS MCP. ``l20_cmc_mcp``
    emits ``PIP, IP, DIP, TIP`` for long fingers, so the L20 CMC-to-MCP
    direction follows the MANUS PIP-to-IP segment. ``l20_native_25`` keeps
    this companion 21-point array conventional and supplies the complete
    five-point long-finger contract separately through
    ``manus_raw_nodes_to_native_manus``. Incomplete,
    duplicate, non-finite, or degenerate skeletons raise ``ValueError``;
    callers must drop that frame rather than sending invented zero points to
    the optimizer.
    """
    if distal_mode not in ("dip", "ip"):
        raise ValueError(f"unknown MANUS distal_mode: {distal_mode!r}")
    if layout not in (
        "landmark",
        "metaglove_pro",
        "l20_root_mcp",
        "l20_cmc_mcp",
        "l20_native_25",
    ):
        raise ValueError(f"unknown MANUS layout: {layout!r}")
    matrix = TRANSFORMS.get(transform)
    if matrix is None:
        raise ValueError(f"unknown MANUS coordinate transform: {transform!r}")

    chains: dict[str, dict[str, np.ndarray]] = {chain: {} for chain in FINGER_CHAINS}
    hand_root: np.ndarray | None = None
    for node in raw_nodes:
        chain = _canonical_chain(getattr(node, "chain_type", ""))
        joint = _canonical_joint(getattr(node, "joint_type", ""))
        position = _node_position(node)

        if chain == "Hand":
            if hand_root is None:
                hand_root = position
            continue
        if chain not in chains or joint is None:
            continue
        if joint in chains[chain]:
            raise ValueError(f"duplicate MANUS node for {chain}/{joint}")
        chains[chain][joint] = position

    landmarks = np.empty((21, 3), dtype=np.float64)
    for chain, slots in FINGER_SLOTS.items():
        chain_nodes = chains[chain]
        if layout == "l20_root_mcp" and chain != "Thumb":
            # The L20 four-finger chain is root/MCP/PIP/TIP. The root is a
            # geometric reference only; the MCP and PIP remain real MANUS
            # nodes so their vector directly drives the L20 MCP axes.
            required = ("MCP", "PIP", "TIP")
        elif layout == "l20_cmc_mcp" and chain != "Thumb":
            # Map MANUS PIP/IP/DIP/TIP to the L20 CMC/MCP/PIP/TIP slots.
            # The native MANUS MCP remains available to the 25-point display
            # and palm-frame reference, but is intentionally not an IK input.
            required = ("PIP", "IP", "DIP", "TIP")
        elif layout == "metaglove_pro":
            required = METAGLOVE_PRO_JOINTS[chain]
        else:
            # l20_native_25 supplies all five long-finger landmarks through
            # manus_raw_nodes_to_native_manus().  This 21-point companion is
            # intentionally conventional because it is only consumed by the
            # unchanged thumb optimizer.
            distal_joint = "DIP" if distal_mode == "dip" else "IP"
            required = ("MCP", "PIP", distal_joint, "TIP")
        missing = [joint for joint in required if joint not in chain_nodes]
        if missing:
            raise ValueError(
                f"MANUS raw_nodes missing {chain} joints required for MediaPipe "
                f"conversion: {missing}"
            )
        if layout == "l20_root_mcp" and chain != "Thumb":
            mcp = chain_nodes["MCP"]
            root = hand_root
            if root is None:
                # Resolve the fallback hand root before constructing the
                # virtual point, using the four actual long-finger MCPs.
                root = np.mean(
                    [chains[name]["MCP"] for name in ("Index", "Middle", "Ring", "Pinky")],
                    axis=0,
                )
            root = root + L20_ROOT_FRACTION * (mcp - root)
            landmarks[list(slots)] = [
                root,
                chain_nodes["MCP"],
                chain_nodes["PIP"],
                chain_nodes["TIP"],
            ]
        else:
            landmarks[list(slots)] = [chain_nodes[joint] for joint in required]

    # A MANUS Hand/root node is preferred. Some firmware profiles do not send
    # it, where the *native MCP* centroid is a deterministic wrist
    # approximation. Do not use the layout slots here: in l20_cmc_mcp those
    # slots are PIP/IP and move with finger flexion.
    if hand_root is None:
        mcp_points = [chains[name].get("MCP") for name in FINGER_CHAINS[1:]]
        if any(point is None for point in mcp_points):
            raise ValueError(
                "MANUS Hand root is missing and native long-finger MCP nodes "
                "are unavailable for wrist fallback"
            )
        hand_root = np.mean(np.asarray(mcp_points, dtype=np.float64), axis=0)
    landmarks[0] = hand_root
    palm_points = None
    if layout == "l20_cmc_mcp":
        # The first long-finger slots are PIP in this layout and can converge
        # during a fist. Validate palm separation using native MCPs instead.
        palm_points = np.asarray(
            [chains["Index"]["MCP"], chains["Pinky"]["MCP"]],
            dtype=np.float64,
        )
    validate_mediapipe_landmarks(landmarks, palm_points=palm_points)
    return landmarks @ matrix.T


def manus_raw_nodes_to_native_manus(raw_nodes: Iterable[object]) -> np.ndarray:
    """Return MANUS's complete wrist + five-joint-per-finger skeleton.

    The result is a ``(25, 3)`` array: thumb ``MCP, PIP, DIP, TIP`` and four
    long fingers ``MCP, PIP, IP, DIP, TIP``. It is for visualization and
    diagnostics only; it must not be supplied to Wuji's 21-point interface.
    """
    chains: dict[str, dict[str, np.ndarray]] = {chain: {} for chain in FINGER_CHAINS}
    hand_root: np.ndarray | None = None
    for node in raw_nodes:
        chain = _canonical_chain(getattr(node, "chain_type", ""))
        joint = _canonical_joint(getattr(node, "joint_type", ""))
        position = _node_position(node)
        if chain == "Hand":
            if hand_root is None:
                hand_root = position
            continue
        if chain not in chains or joint is None:
            continue
        if joint in chains[chain]:
            raise ValueError(f"duplicate MANUS node for {chain}/{joint}")
        chains[chain][joint] = position

    landmarks = np.empty((25, 3), dtype=np.float64)
    for chain, slots in NATIVE_MANUS_SLOTS.items():
        chain_nodes = chains[chain]
        joints = NATIVE_MANUS_JOINTS[chain]
        missing = [joint for joint in joints if joint not in chain_nodes]
        if missing:
            raise ValueError(
                f"MANUS raw_nodes missing native {chain} joints: {missing}"
            )
        landmarks[list(slots)] = [chain_nodes[joint] for joint in joints]
    landmarks[0] = hand_root if hand_root is not None else np.mean(
        landmarks[[5, 10, 15, 20]], axis=0
    )
    return landmarks


def manus_raw_nodes_to_palm_frame_reference(
    raw_nodes: Iterable[object],
    *,
    transform: str = "manus_legacy_wuji",
) -> np.ndarray:
    """Return stable MANUS palm-frame references in the Wuji input frame.

    The returned points are ``[wrist, index MCP, middle MCP]``.  They are kept
    separate from the 21-point IK layout because ``l20_cmc_mcp`` deliberately
    puts PIP/IP into the index/middle slots consumed by Wuji.  Using those
    replacement points to estimate the palm frame would rotate every target,
    including the thumb, as the fingers bend.
    """
    matrix = TRANSFORMS.get(transform)
    if matrix is None:
        raise ValueError(f"unknown MANUS coordinate transform: {transform!r}")
    native = manus_raw_nodes_to_native_manus(raw_nodes)
    references = native[[0, 5, 10]].copy()
    references -= references[0:1]
    return references @ matrix.T


def validate_mediapipe_landmarks(
    landmarks: np.ndarray,
    *,
    palm_points: np.ndarray | None = None,
) -> None:
    """Raise ``ValueError`` unless landmarks are usable by the retargeter."""
    values = np.asarray(landmarks, dtype=np.float64)
    if values.shape != (21, 3):
        raise ValueError(f"expected MANUS landmarks with shape (21, 3), got {values.shape}")
    if not np.isfinite(values).all():
        raise ValueError("MANUS landmarks contain non-finite coordinates")

    # Four coincident points on one finger have previously resulted from a
    # partial MANUS stream.  Such a frame makes palm-frame estimation unstable.
    for chain, slots in FINGER_SLOTS.items():
        points = values[list(slots)]
        segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if np.any(segment_lengths <= 1e-7):
            raise ValueError(f"MANUS {chain} landmarks are degenerate")

    if palm_points is None:
        palm_width = np.linalg.norm(values[17] - values[5])
    else:
        references = np.asarray(palm_points, dtype=np.float64)
        if references.shape != (2, 3) or not np.isfinite(references).all():
            raise ValueError("MANUS palm reference points are invalid")
        palm_width = np.linalg.norm(references[1] - references[0])
    if palm_width <= 1e-7:
        raise ValueError("MANUS palm landmarks are degenerate")


def _canonical_chain(value: object) -> str | None:
    return _CHAIN_ALIASES.get(str(value).strip().lower())


def _canonical_joint(value: object) -> str | None:
    return _JOINT_ALIASES.get(str(value).strip().lower())


def _node_position(node: object) -> np.ndarray:
    try:
        position = node.pose.position
        values = np.asarray([position.x, position.y, position.z], dtype=np.float64)
    except AttributeError as exc:
        raise ValueError("MANUS raw node does not contain pose.position") from exc
    if not np.isfinite(values).all():
        raise ValueError("MANUS raw node contains non-finite coordinates")
    return values
